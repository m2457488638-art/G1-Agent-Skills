# Load Pinocchio before Kit loads its own Assimp (Unitree task registry imports Pink).
import pinocchio
import os, sys
from isaaclab.app import AppLauncher

import argparse

parser = argparse.ArgumentParser()
parser.add_argument("--gui", action="store_true")
parser.add_argument("--seed", type=int, default=1)
parser.add_argument("--handoff", action="store_true")
parser.add_argument("--left-only", action="store_true")
parser.add_argument("--place", action="store_true")
parser.add_argument("--check-placement", action="store_true")
parser.add_argument("--restore-xy-mm", nargs=2, type=int)
parser.add_argument("--resident", action="store_true")
args = parser.parse_args()
if args.left_only and args.restore_xy_mm is None:
    args.restore_xy_mm = (380, -10)
from workspace import valid_xy

if args.restore_xy_mm and not valid_xy(*args.restore_xy_mm):
    parser.error("Invalid setup")
if args.check_placement:
    args.place = True
if args.place and (not args.gui or args.left_only):
    parser.error("--place requires --gui and a right-hand start")
from protocol import ROOT, FLOW, write, check, uuid4, FREE, actions

session = ROOT / str(uuid4())
session.mkdir(parents=True, mode=0o700)
print("SESSION", session.name)
gui = args.gui
launcher = AppLauncher(headless=not gui, enable_cameras=True, device="cpu")
sys.path.insert(0, os.environ["PROJECT_ROOT"])
import torch
from avoidance import Arm, JOINTS, clearance, path as plan_path
import numpy as np
import json, time
from vision import Rig
from localize import locate
from planner import preview
from official import create, Frame, TASK

torch.set_num_threads(1)
env = create(args.seed)
ctx = env.sim
if gui:
    # Isaac Lab's STOP callback renders until Play resumes, including on
    # window close. Let serve() pump the UI and observe Kit exit instead.
    ctx._disable_app_control_on_stop_handle = True
robot = env.scene["robot"]
cube = env.scene["object"]
frame = Frame(robot)
rig = Rig(session, env.scene, frame)
dt = ctx.get_physics_dt()


def wrist():
    return frame.local(robot.data.body_pos_w[0, w])


def select_arm(side):
    global w, f, arm, hand, offset, model, links
    offset = torch.tensor([0.1802, 0.00335 if side == "left" else -0.00335, 0.0])
    w = robot.body_names.index(f"{side}_wrist_yaw_link")
    f = [robot.body_names.index(f"{side}_hand_Link{i}_3") for i in (1, 2)]
    arm = [robot.joint_names.index(f"{side}_{n}_joint") for n in JOINTS]
    links = [robot.body_names.index(f"{side}_{n}_link") for n in JOINTS]
    model = Arm(side, robot.data.joint_pos_limits[0, arm].numpy())
    hand = [robot.joint_names.index(f"{side}_hand_Joint{i}_1") for i in (1, 2)]


select_arm("right")
q = robot.data.default_joint_pos.clone()
robot.write_joint_state_to_sim(q, torch.zeros_like(q))
base = "/World/envs/env_0/Robot/"
filters = [
    base + n
    for n in robot.body_names
    if n.startswith(("right_", "left_"))
    and any(k in n for k in ("elbow", "wrist", "hand", "shoulder_yaw"))
]
contacts = robot._physics_sim_view.create_rigid_contact_view(
    base + "torso_link", filter_patterns=filters
)
print("CONTACTS", contacts.sensor_count, contacts.filter_count, filters)
if (
    contacts.sensor_count != 1
    or contacts.filter_count != len(filters)
    or len(filters) < 20
):
    raise RuntimeError("Incomplete arm contact monitor")
from pxr import PhysxSchema
import omni.usd

stage = omni.usd.get_context().get_stage()
enabled = [
    str(p.GetPath())
    for p in stage.Traverse()
    if str(p.GetPath()).startswith(base.rstrip("/"))
    and p.HasAPI(PhysxSchema.PhysxArticulationAPI)
    and PhysxSchema.PhysxArticulationAPI(p).GetEnabledSelfCollisionsAttr().Get()
]
print("SELF_COLLISION", enabled)
if not enabled:
    raise RuntimeError("Self collision disabled")
metrics = dict(
    min_gap_m=1.0,
    peak_contact_n=0.0,
    samples=0,
    filters=len(filters),
    self_collision=True,
)


def step(goal, grip):
    if goal is not None:
        q[0, arm] = torch.as_tensor(goal, dtype=q.dtype)
    q[0, hand] = grip
    env.action_manager.process_action(q - robot.data.default_joint_pos)
    env.action_manager.apply_action()
    robot.write_data_to_sim()
    ctx.step(render=gui and ctx.current_time_step_index % 6 == 0)
    if gui and not launcher.app.is_running():
        # Unwind through finally even when closing during an action.
        raise SystemExit(0)
    robot.update(dt)
    cube.update(dt)
    forces = contacts.get_contact_force_matrix(dt=dt)
    peak = float(torch.linalg.vector_norm(forces.reshape(-1, 3), dim=1).max())
    actual = frame.local(robot.data.body_pos_w[0, links]).numpy()
    predicted = model.fk(robot.data.joint_pos[0, arm].numpy())[0]
    gap = float(clearance(np.vstack([actual, predicted[-1]])).min())
    metrics.update(
        min_gap_m=min(gap, metrics["min_gap_m"]),
        peak_contact_n=max(peak, metrics["peak_contact_n"]),
        samples=metrics["samples"] + 1,
    )
    if not np.isfinite([gap, peak]).all() or peak > 0.01 or gap < 0.001:
        raise RuntimeError(f"Collision guard {metrics}, {actual}")


def position():
    return frame.local(cube.data.root_pos_w[0])


class Task:
    def __init__(self):
        self.grip = -0.019
        for _ in range(100):
            step(None, self.grip)
        self.start = torch.tensor(model.fk(q[0, arm].numpy())[0][-1], dtype=q.dtype)
        self.panel = None
        self.frame_no = 0
        if args.restore_xy_mm:
            x, y = args.restore_xy_mm
            cube.write_root_pose_to_sim(frame.pose(x, y))
            cube.write_root_velocity_to_sim(torch.zeros((1, 6)))
            for _ in range(60):
                step(None, self.grip)
        if args.place:
            from placement import Placement

            self.panel = Placement(cube, frame)
            self.panel.enable(True)
            if args.check_placement:
                for i, x in enumerate((380, 400, 380)):
                    self.panel.sliders[0].model.set_value(x)
                    self.preview()
                    rig.capture(ctx, robot, f"setup{i}")
                print("PLACEMENT CHECK captured")
        if args.left_only:
            select_arm("left")
            self.start = torch.tensor(model.fk(q[0, arm].numpy())[0][-1], dtype=q.dtype)
            self.grip = float(robot.data.joint_pos[0, hand].mean())
            self.frames = self.view("on_table", left_only=True)
        else:
            self.publish("ready")

    def preview(self):
        if self.panel and self.panel.update():
            for _ in range(6):
                step(None, self.grip)
            return True
        return False

    def publish(self, phase, **info):
        self.state = dict(
            phase=phase,
            session=session.name,
            task=TASK,
            setup_xy_mm=self.panel.read() if self.panel and phase == "ready" else None,
            safety=metrics.copy(),
            allowed=actions(phase),
            token=uuid4().hex,
            next=(
                "center" if args.handoff and phase == "over_target" else FLOW.get(phase)
            ),
            wrist=wrist().tolist(),
            fingers=robot.data.joint_pos[0, hand].tolist(),
            **info,
        )
        write(session / "state.json", self.state)
        print("STATE", phase)

    def view(self, phase, **info):
        self.frame_no += 1
        key = f"{self.frame_no:04}-{phase}"
        frames = rig.capture(ctx, robot, key)
        self.publish(
            phase, images={n: str(session / f"{key}-{n}.png") for n in frames}, **info
        )
        return frames

    def move(self, point, end=None, yaw=None):
        if yaw is None:
            yaw = getattr(self, "yaw", 0.0)
        if end is None:
            end = self.grip
        if end != self.grip and np.allclose(self.start, point, atol=0.001):
            route = [None] * 110
        else:
            route = plan_path(
                model, q[0, arm].numpy().astype(float), np.asarray(point), yaw
            )
        for i, joints in enumerate(route):
            u = (i + 1) / len(route)
            step(joints, self.grip + u * u * (3 - 2 * u) * (end - self.grip))
        for _ in range(42):
            step(None, end)
        self.start, self.grip, self.yaw = torch.tensor(point), end, yaw

    def travel(self, goal):
        side = goal[0] < 0.317 and model.sign == 1
        if side != (getattr(self, "yaw", 0.0) > 1):
            self.move((0.354, -0.09, 0.925), yaw=0.35)
        self.move(goal, yaw=np.pi / 2 if side else 0.0)

    def left_delivery(self, dst):
        via = ((0.354, 0.09, 0.925), -0.35)
        angle = -np.pi / 2 if dst[0] < 0.317 and dst[1] < 0.08 else 0.0
        high = ((*dst[:2], 0.925), angle)
        return [via, high, (dst, angle), high, via, ((0.36, 0.17, 0.925), 0.0)]

    def reset_plan(self):
        select_arm("right")
        self.start = torch.tensor(model.fk(q[0, arm].numpy())[0][-1], dtype=q.dtype)
        self.grip = float(robot.data.joint_pos[0, hand].mean())
        self.frames = None
        self.publish("ready")

    def execute(self, req):
        action = req["action"]
        if action == "stop":
            self.publish("stopped")
        elif action == "retreat":
            self.move(self.high, -0.019)
            self.reset_plan()
        elif action == "place":
            self.panel.place(*req["xy"])
            for _ in range(12):
                step(None, self.grip)
            self.reset_plan()
        elif action == "observe":
            select_arm("right")
            self.grip = float(robot.data.joint_pos[0, hand].mean())
            for _ in range(48):
                step(None, self.grip)
            self.start = torch.tensor(model.fk(q[0, arm].numpy())[0][-1], dtype=q.dtype)
            self.frames = self.view("observed")
        elif action == "left_view":
            select_arm("left")
            self.grip = float(robot.data.joint_pos[0, hand].mean())
            self.move((0.39, 0.325, 0.925), yaw=0.0)
            self.frames = self.view("observed")
        elif action == "prepare":
            select_arm("right")
            self.start = torch.tensor(model.fk(q[0, arm].numpy())[0][-1], dtype=q.dtype)
            self.grip = float(robot.data.joint_pos[0, hand].mean())
            self.pick = locate(self.frames, req["pixels"])
            self.high = (*self.pick[:2], 0.925)
            # Check the full approach, descent and lift before moving to an edited pose.
            probe = q[0, arm].numpy().astype(float)
            side = self.pick[0] < 0.317
            yaw = np.pi / 2 if side else 0.0
            legs = [((*self.start[:2].tolist(), 0.925), getattr(self, "yaw", 0.0))]
            if side != (getattr(self, "yaw", 0.0) > 1):
                legs.append(((0.354, -0.09, 0.925), 0.35))
            for point, angle in legs + [
                (point, yaw)
                for point in (self.high, (*self.pick[:2], 0.885), self.pick, self.high)
            ]:
                probe = plan_path(model, probe, np.asarray(point), angle)[-1]
            self.dst = (0.38, req["target_y"], self.pick[2])
            self.drop_high = (*self.dst[:2], 0.925)
            self.publish("prepared", pick=self.pick, drop=self.dst)
        elif action == "approach":
            self.goal = None
            self.initial = position()
            self.move((*self.start[:2].tolist(), 0.925))
            self.travel(self.high)
            self.move((*self.pick[:2], 0.885))
            self.view("aligned")
        elif action == "grasp":
            self.move(self.pick)
            self.move(self.pick, 0.018)
            self.move(self.high)
            self.lift = position()
            rise = float(self.lift[2] - self.initial[2])
            self.view("lifted", lift_m=rise, passed=rise > 0.05)
        elif action == "target":
            if not self.state["passed"]:
                raise ValueError("Failed lift")
            left = model.sign == -1
            dst, revision = preview(
                req["goal"], self.frames["head"], self.pick, left=left
            )
            if left:
                points = self.left_delivery(dst)
                probe = q[0, arm].numpy().astype(float)
                for point, angle in points:
                    probe = plan_path(model, probe, np.asarray(point), angle)[-1]
                self.delivery = points
                self.state.update(
                    phase="left_targeted",
                    allowed=actions("left_targeted"),
                    next="transport",
                )
            self.goal = req["goal"]
            self.dst = dst
            self.drop_high = (*dst[:2], 0.925)
            self.state.update(
                goal=self.goal, drop=dst, revision=revision, token=uuid4().hex
            )
            write(session / "state.json", self.state)
        elif action == "transport":
            if model.sign == -1:
                for point, angle in self.delivery[:-4]:
                    self.move(point, yaw=angle)
            else:
                self.travel(self.drop_high)
            self.transfer = position()
            self.view(
                "left_over_target" if model.sign == -1 else "over_target",
                drop=self.dst,
                goal=self.goal,
                transfer_error_m=float(
                    torch.linalg.norm(self.transfer[:2] - torch.tensor(self.dst[:2]))
                ),
                lift_m=float(self.transfer[2] - self.initial[2]),
            )
        elif action == "center":
            self.goal = None
            for y in torch.linspace(float(self.start[1]), -0.01, 5)[1:].tolist():
                self.travel((0.38, y, 0.925))
            self.dst = (0.38, -0.01, self.pick[2])
            self.drop_high = (0.38, -0.01, 0.925)
            self.transfer = position()
            self.view("centered")
        elif action == "left_approach":
            self.pick = locate(self.frames, req["pixels"], left=True)
            self.high = (*self.pick[:2], 0.925)
            select_arm("left")
            probe = q[0, arm].numpy().astype(float)
            self.start = torch.tensor(model.fk(probe)[0][-1], dtype=q.dtype)
            self.grip = float(robot.data.joint_pos[0, hand].mean())
            self.yaw = 0.0
            above = (*self.pick[:2], 0.885)
            approach = [(0.38, 0.15, 0.925), self.high, above]
            for point in approach + [self.pick, self.high]:
                probe = plan_path(model, probe, np.asarray(point), 0.0)[-1]
            self.initial = self.rest = position()
            self.publish("left_moving")
            self.move(self.start.tolist(), -0.019)
            for point in approach:
                self.move(point)
            self.view("left_aligned", pick=self.pick)
        elif action == "left_grasp":
            self.move(self.pick)
            self.move(self.pick, 0.018)
            self.move(self.high)
            self.lift = position()
            rise = float(self.lift[2] - self.rest[2])
            self.view("left_lifted", lift_m=rise, passed=rise > 0.05)
            write(session / "left_result.json", self.state)
        elif action == "left_release":
            self.move(self.pick)
            self.move(self.pick, -0.019)
            self.move(self.high)
            self.move((0.38, 0.15, 0.925))
            final = position()
            err = float(torch.linalg.norm(final - self.rest))
            speed = float(torch.linalg.norm(cube.data.root_lin_vel_w))
            passed = bool(
                err < 0.015
                and speed < 0.01
                and robot.data.joint_pos[0, hand].max() < -0.01
                and robot.data.body_pos_w[0, f, 2].min() - final[2] > 0.06
            )
            self.view(
                "finished",
                passed=passed,
                final_xyz=final.tolist(),
                error_m=err,
                speed_m_s=speed,
            )
            write(session / "left_release.json", self.state)
        elif action == "release":
            centered = self.state["phase"] == "centered"
            if self.state["phase"] == "lifted":
                self.dst, self.drop_high, self.transfer = (
                    self.pick,
                    self.high,
                    self.lift,
                )
            if self.state["phase"] == "lifted":
                self.goal = None
            self.move(self.dst)
            self.move(self.dst, -0.019)
            self.move(self.drop_high)
            if model.sign == -1:
                for point, angle in self.delivery[-2:]:
                    self.move(point, yaw=angle)
            elif self.goal or self.yaw > 1:
                self.travel((0.36, -0.17, 0.925))
            final = position()
            error = float(torch.linalg.norm(final - torch.tensor(self.dst)))
            rise = float(self.lift[2] - self.initial[2])
            speed = float(torch.linalg.norm(cube.data.root_lin_vel_w))
            passed = bool(
                rise > 0.05
                and self.transfer[2] - self.initial[2] > 0.05
                and abs(self.transfer[1] - self.dst[1]) < 0.02
                and error < 0.015
                and speed < 0.01
                and robot.data.body_pos_w[0, f, 2].min() - final[2] > 0.06
                and robot.data.joint_pos[0, hand].max() < -0.01
            )
            inside = None
            if self.goal and self.goal["kind"] == "yellow":
                from isaaclab.utils.math import matrix_from_quat

                # Project the 60 mm cube onto both axes of the 80 mm opening.
                axes = frame.R.T @ matrix_from_quat(cube.data.root_quat_w)[0]
                extent = 0.03 * axes[:2].abs().sum(dim=1)
                inside = bool(
                    torch.all(
                        (final[:2] - torch.tensor(self.dst[:2])).abs() + extent < 0.04
                    )
                )
                passed = passed and inside
            if centered and passed:
                self.move((0.38, -0.09, 0.925))
                self.move((0.38, -0.18, 0.925))
                select_arm("left")
                self.start = torch.tensor(
                    model.fk(q[0, arm].numpy())[0][-1], dtype=q.dtype
                )
                self.grip = float(robot.data.joint_pos[0, hand].mean())
                self.frames = self.view(
                    "on_table", right_release_passed=passed, error_m=error
                )
                write(session / "right_result.json", self.state)
                return
            self.view(
                "finished",
                passed=passed,
                lift_m=rise,
                error_m=error,
                final_xyz=final.tolist(),
                inside_yellow=inside,
                goal=self.goal,
                drop=self.dst,
                speed_m_s=speed,
                localization_error_m=float(
                    torch.linalg.norm(self.initial - torch.tensor(self.pick))
                ),
            )
            write(session / "result.json", self.state)


def serve():
    task = Task()
    if args.resident:
        tmp = ROOT / "current.tmp"
        tmp.write_text(f"{os.getpid()} {session.name}\n")
        tmp.replace(ROOT / "current")
    while launcher.app.is_running():
        if (
            ctx.is_playing()
            and task.panel
            and task.state["phase"] in FREE
            and task.preview()
        ):
            task.reset_plan()
        for path in sorted(session.glob("*.request")):
            path = path.rename(path.with_suffix(".received"))
            accepted = False
            try:
                req = json.loads(path.read_text())
                action = req["action"]
                if action == "status":
                    task.state["timeline_playing"] = bool(ctx.is_playing())
                    write(path.with_suffix(".reply"), task.state)
                    continue
                check(task.state, req)
                if action != "stop" and not ctx.is_playing():
                    raise ValueError("Timeline paused. Resume Play before moving.")
                if action == "place" and not task.panel:
                    raise ValueError("Start with --place")
                if task.panel:
                    task.panel.enable(False)
                accepted = True
                task.execute(req)
                reply = task.state
            except Exception as exc:
                if accepted and (
                    action not in ("prepare", "left_approach", "target")
                    or task.state["phase"] == "left_moving"
                ):
                    task.publish("fault")
                reply = dict(error=str(exc), phase=task.state["phase"])
            if task.panel:
                task.panel.sync()
                task.panel.enable(task.state["phase"] in FREE)
            write(path.with_suffix(".reply"), reply)
            if task.state["phase"] == "stopped":
                return
        if gui:
            ctx.render()
        time.sleep(0.05)


try:
    serve()
finally:
    current = ROOT / "current"
    if (
        args.resident
        and current.exists()
        and current.read_text().split()[-1] == session.name
    ):
        current.unlink()
    ctx._disable_app_control_on_stop_handle = True
    try:
        env.close()
    finally:
        launcher.app.close()

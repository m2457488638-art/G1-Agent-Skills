"""Single official Gym task, driven via its action manager without episodic resets."""

import gymnasium as gym
import torch
import tasks.g1_tasks.pick_place_redblock_g1_29dof_dex1

TASK = "Isaac-PickPlace-RedBlock-G129-Dex1-Joint"
CAMERAS = dict(
    head="front_camera", left="left_wrist_camera", right="right_wrist_camera"
)


def create(seed):
    cfg = gym.spec(TASK).kwargs["env_cfg_entry_point"]()
    cfg.seed = seed
    cfg.sim.device = "cpu"
    cfg.sim.dt = 1 / 240
    cfg.scene.num_envs = 1
    cfg.scene.world_camera = None
    # Read sensors directly, bypass Unitree's external shared-memory observation writers.
    cfg.observations.policy = None
    for key in CAMERAS.values():
        camera = getattr(cfg.scene, key)
        camera.data_types = ["rgb", "distance_to_image_plane"]
        camera.update_latest_camera_pose = True
        camera.spawn.clipping_range = (0.01, 100.0)
    robot = cfg.scene.robot
    robot.spawn.rigid_props.disable_gravity = True
    robot.spawn.articulation_props.enabled_self_collisions = True
    robot.init_state.joint_pos.update(
        right_shoulder_roll_joint=-0.12,
        left_shoulder_roll_joint=0.12,
        left_elbow_joint=-0.32,
        left_wrist_pitch_joint=0.32,
        left_hand_Joint1_1=-0.019,
        left_hand_Joint2_1=-0.019,
        right_elbow_joint=-0.32,
        right_wrist_pitch_joint=0.32,
        right_hand_Joint1_1=-0.019,
        right_hand_Joint2_1=-0.019,
    )
    # Compensate for deflection under the official 1 kg payload.
    robot.actuators["arms"].stiffness = 550.0
    robot.actuators["arms"].damping = 18.0
    hands = robot.actuators["hands"]
    hands.friction = 0.0
    hands.stiffness = 800.0
    hands.damping = 10.0
    cfg.viewer.eye = (-3.1, -4.9, 1.55)
    cfg.viewer.lookat = (-4.2, -4.04, 0.98)
    table_layer = local_textures(cfg.scene.packing_table.spawn.usd_path)
    env = gym.make(TASK, cfg=cfg).unwrapped
    print("TASK", TASK, env.scene)
    return env


class Frame:
    """Robot-forward x, left y, world height. Fixed base yaw only."""

    def __init__(self, robot):
        from isaaclab.utils.math import matrix_from_quat

        self.origin = robot.data.root_pos_w[0].clone()
        self.origin[2] = 0
        self.rotation = torch.nn.functional.normalize(
            robot.data.root_quat_w.clone(), dim=-1
        )
        self.R = matrix_from_quat(self.rotation)[0]
        assert torch.allclose(self.R[2], torch.tensor([0.0, 0.0, 1.0]), atol=1e-4)

    def local(self, p):
        return (p - self.origin) @ self.R

    def world(self, p):
        return p @ self.R.T + self.origin

    def pose(self, x, y):
        return torch.cat(
            [self.world(torch.tensor([[x / 1000, y / 1000, 0.835]])), self.rotation],
            dim=1,
        )


def local_textures(path):
    """Resolve the table's remote texture attributes in memory, never save the USD."""
    from pathlib import Path
    from pxr import Sdf

    layer = Sdf.Layer.FindOrOpen(path)
    paths = []
    layer.Traverse("/", paths.append)
    with Sdf.ChangeBlock():
        for key in paths:
            attr = layer.GetObjectAtPath(key)
            if (
                not isinstance(attr, Sdf.AttributeSpec)
                or attr.typeName != Sdf.ValueTypeNames.Asset
            ):
                continue
            value = attr.default
            if value and value.path.startswith(("http://", "https://")):
                file = (
                    Path(path).parent / "PackingTable" / value.path.split("://", 1)[1]
                )
                if file.is_file():
                    attr.default = Sdf.AssetPath(str(file))
    return layer

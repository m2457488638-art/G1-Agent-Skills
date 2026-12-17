from workspace import valid_xy
import json
from pathlib import Path
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1] / "runs"
FLOW = {
    "finished": "observe",
    "ready": "observe",
    "observed": "prepare",
    "prepared": "approach",
    "aligned": "grasp",
    "lifted": "transport",
    "over_target": "release",
    "centered": "release",
    "on_table": "left_approach",
    "left_aligned": "left_grasp",
    "left_lifted": "left_release",
    "left_targeted": "transport",
    "left_over_target": "release",
}


def write(path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, allow_nan=False))
    tmp.replace(path)


FREE = {"ready", "observed", "prepared", "finished", "on_table"}


def actions(phase):
    allowed = {FLOW[phase]} if phase in FLOW else set()
    if phase in FREE:
        allowed.update(("observe", "place"))
    if phase in ("aligned", "left_aligned"):
        allowed.add("retreat")
    if phase in ("over_target", "lifted"):
        allowed.update(("center", "release"))
    if phase == "observed":
        allowed.update(("left_approach", "left_view"))
    if phase == "left_lifted":
        allowed.add("target")
    if phase == "left_targeted":
        allowed.update(("transport", "target", "left_release"))
    if phase == "lifted":
        allowed.add("target")
    return sorted(allowed)


def check(state, req):
    if req["action"] == "stop":
        if req.get("confirm_close") != "关闭仿真":
            raise ValueError("Explicit close confirmation required")
        return
    if (
        req["action"] not in actions(state["phase"])
        or req.get("token") != state["token"]
    ):
        raise ValueError("Wrong phase or stale token")
    if (
        req["action"]
        in ("grasp", "transport", "release", "center", "left_grasp", "left_release")
        and not req.get("review", "").strip()
    ):
        raise ValueError("Visual review required")
    if req["action"] == "place":
        x, y = req["xy"]
        if not valid_xy(x, y):
            raise ValueError("Invalid position (mm)")
    if req["action"] == "prepare" and not -0.28 <= req["target_y"] <= -0.23:
        raise ValueError("Invalid drop zone")

"""Load only the project's trusted action source at a stationary checkpoint."""

from pathlib import Path
import hashlib
import math

SOURCE = Path(__file__).with_name("placement_actions.py")


def preview(goal, frame, pick, left=False):
    source = SOURCE.read_bytes()
    module = {"__name__": "placement_actions"}
    exec(compile(source, str(SOURCE), "exec"), module)
    dest = tuple(map(float, module["plan"](goal, frame, pick)))
    x, y, z = dest
    if not (
        0.23 <= x <= 0.41
        and -0.28 <= (-y if left else y) <= 0.025
        and math.isclose(z, pick[2])
        and 0.81 < z < 0.84
    ):
        raise ValueError("Outside selected arm table workspace")
    return dest, hashlib.sha256(source).hexdigest()[:12]

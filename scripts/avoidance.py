"""G129 Dex1 arm FK and bounded Cartesian path planning, in the base yaw frame."""

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

JOINTS = (
    "shoulder_pitch",
    "shoulder_roll",
    "shoulder_yaw",
    "elbow",
    "wrist_roll",
    "wrist_pitch",
    "wrist_yaw",
)
AXES = np.eye(3)[[1, 0, 2, 1, 0, 1, 2]]


def rz(yaw):
    return Rotation.from_rotvec([0, 0, yaw]).as_matrix()


class Arm:
    def __init__(self, side, limits):
        self.sign = s = 1 if side == "right" else -1
        self.bounds = limits.T + np.array([[0.015], [-0.015]])
        self.offset = np.array([0.1802, -s * 0.00335, 0])
        self.xyz = np.array(
            [
                [0.0039563, -s * 0.10021, 0.24778],
                [0, -s * 0.038, -0.013831],
                [0, -s * 0.00624, -0.1032],
                [0.015783, 0, -0.080518],
                [0.1, -s * 0.00188791, -0.01],
                [0.038, 0, 0],
                [0.046, 0, 0],
            ]
        )
        self.fixed = Rotation.from_quat(
            [
                [-s * 0.13920148, 0.000013872, s * 0.000098687, 0.99026406],
                [s * 0.13917178, 0, 0, 0.99026823],
            ]
        ).as_matrix()

    def fk(self, q):
        p = np.array([-0.0039635, 0, 0.804])
        r = np.eye(3)
        pts = []
        for i, m in enumerate(Rotation.from_rotvec(AXES * q[:, None]).as_matrix()):
            p = p + r @ self.xyz[i]
            pts.append(p)
            if i < 2:
                r = r @ self.fixed[i]
            r = r @ m
        return np.array(pts + [p + r @ self.offset]), r

    def solve(self, q, goal, yaw):
        def error(a):
            pts, r = self.fk(a)
            return np.r_[
                pts[-1] - goal,
                0.13 * Rotation.from_matrix(r @ rz(yaw).T).as_rotvec(),
                0.006 * (a - q),
                np.maximum(0, 0.192 + self.sign * pts[3, 1]) * 0.2,
                0.002 * a[1],
                np.minimum(0, clearance(pts) - 0.009) * 0.8,
            ]

        res = least_squares(
            error, np.clip(q, *self.bounds), bounds=self.bounds, max_nfev=50
        )
        return res.x, np.linalg.norm(res.fun[:6])


# Torso mesh bounds in the base frame, sampled capsules from upper arm through palm.
def clearance(p):
    sample = (
        p[2:7, None] + (p[3:8] - p[2:7])[:, None] * np.linspace(0, 1, 11)[None, :, None]
    )
    delta = np.maximum(np.abs(sample[:, :, :2] - [0.005, 0]) - [0.076, 0.108], 0)
    return np.linalg.norm(delta, axis=2).min(axis=1) - [
        0.034,
        0.039,
        0.035,
        0.034,
        0.039,
    ]


def path(model, q, goal, yaw):
    from scipy.interpolate import PchipInterpolator

    p, r = model.fk(q)
    start = p[-1]
    a = np.arctan2(r[1, 0], r[0, 0])
    n = max(
        2,
        int(np.ceil(np.linalg.norm(goal - start) / 0.016)),
        int(np.ceil(abs(a - yaw) / 0.14)),
    )
    knots = [q]
    for u in np.linspace(0, 1, n + 1)[1:]:
        j, e = model.solve(knots[-1], start + u * (goal - start), a + u * (yaw - a))
        if e > 0.004:
            raise ValueError(f"IK residual {e:.4f} at {u:.2f} for {goal}")
        knots.append(j)
    # Space knots by joint displacement to slow down near singularities.
    t = np.r_[
        0, np.cumsum(np.maximum(0.03, np.max(np.abs(np.diff(knots, axis=0)), axis=1)))
    ]
    interp = PchipInterpolator(t / t[-1], knots)
    count = max(140, int(240 * t[-1] * 1.45))
    for _ in range(6):
        u = np.linspace(0, 1, count + 1)
        route = interp(u**3 * (10 - 15 * u + 6 * u * u))
        if np.abs(np.diff(route, axis=0)).max() < 0.007:
            break
        count = int(count * 1.3)
    else:
        raise ValueError("Joint speed limit")
    for j in route:
        pts, _ = model.fk(j)
        if clearance(pts).min() < 0.002 or pts[3:7, 2].min() < 0.814:
            raise ValueError(f"Unsafe path to {goal}: {clearance(pts)}, {pts[:,2]}")
    return route

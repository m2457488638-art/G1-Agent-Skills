"""Reloadable placement planners. Coordinates are in the horizontal robot frame."""

import numpy as np


def cloud(frame):
    z = frame["depth"]
    v, u = np.indices(z.shape)
    rays = (
        np.stack((u + 0.5, v + 0.5, np.ones_like(z)), axis=-1)
        @ np.linalg.inv(frame["K"]).T
    )
    with np.errstate(invalid="ignore"):
        return (rays * z[..., None]) @ frame["R"].T + frame["eye"]


def plan(goal, frame, pick):
    p = cloud(frame)
    floor = pick[2] - 0.03
    on_table = np.abs(p[:, :, 2] - floor) < 0.004
    kind = goal["kind"]
    if kind == "yellow":
        r, g, b = frame["rgb"].astype(float).transpose(2, 0, 1)
        pts = p[on_table & (r > 140) & (g > 140) & (b < 0.75 * r) & (b < 0.75 * g), :2]
        if len(pts) < 120:
            raise ValueError("Yellow outline not visible")
        lo, hi = np.percentile(pts, [1, 99], axis=0)
        if np.any(np.abs(hi - lo - 0.10) > 0.009):
            raise ValueError("Incomplete yellow outline")
        xy = (lo + hi) / 2
        for axis in range(2):
            for edge in [lo, hi]:
                if (abs(pts[:, axis] - edge[axis]) < 0.009).sum() < 40:
                    raise ValueError("Missing edge")
    elif kind == "pixel":
        u, v = goal["uv"]
        if not (
            type(u) == type(v) == int
            and 0 <= v < p.shape[0]
            and 0 <= u < p.shape[1]
            and on_table[v, u]
        ):
            raise ValueError("Expected a visible table pixel")
        xy = p[v, u, :2]
    elif kind == "offset":
        if np.shape(goal["meters"]) != (2,) or not np.isfinite(goal["meters"]).all():
            raise ValueError("Expected two finite offsets in meters")
        xy = np.asarray(pick[:2]) + np.asarray(goal["meters"], dtype=float)
    else:
        raise ValueError("Unknown placement action")
    region = np.max(np.abs(p[:, :, :2] - xy), axis=-1) < 0.034
    if (
        np.sum(region & on_table) < 200
        or np.sum(region & (p[:, :, 2] > floor + 0.008)) > 15
    ):
        raise ValueError("Target occupied or not visible in observation")
    return (*xy, pick[2])

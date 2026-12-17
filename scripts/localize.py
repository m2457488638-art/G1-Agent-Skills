"""Convert VLM pixel selections into a world-frame TCP target for a 60 mm cube."""

import numpy as np
from workspace import X_MM, Y_MM
import cv2


def points(frame, pixel):
    rgb = frame["rgb"].astype(float)
    r, g, b = rgb.transpose(2, 0, 1)
    mask = (r > 60) & (r > 1.45 * g) & (r > 1.45 * b)
    _, labels = cv2.connectedComponents(mask.astype("uint8"))
    if (
        isinstance(pixel, list)
        and len(pixel) == 2
        and all(isinstance(x, list) for x in pixel)
    ):
        return np.concatenate([points(frame, x) for x in pixel])
    u, v = pixel
    if type(u) is not int or type(v) is not int:
        raise ValueError("Expected integer pixels")
    if not (0 <= u < mask.shape[1] and 0 <= v < mask.shape[0]) or not mask[v, u]:
        raise ValueError("Selection outside red surface")
    y, x = np.where(labels == labels[v, u])
    z = frame["depth"][y, x]
    valid = np.isfinite(z) & (z > 0.01) & (z < 1.5)
    rays = np.stack((x + 0.5, y + 0.5, np.ones(len(x))), 1)[valid]
    return (rays @ np.linalg.inv(frame["K"]).T * z[valid, None]) @ frame["R"].T + frame[
        "eye"
    ]


def locate(frames, pixels, left=False):
    clouds = []
    for name, frame in frames.items():
        if pixels[name] is None:
            continue
        cloud = points(frame, pixels[name])
        if not len(cloud):
            raise ValueError("No valid depth")
        print("CLOUD", name, len(cloud), np.percentile(cloud, [1, 99], axis=0))
        surface = cloud[(cloud[:, 2] > 0.84) & (cloud[:, 2] < 0.9)]
        if len(surface) < 50:
            continue
        top = surface[abs(surface[:, 2] - np.percentile(surface[:, 2], 95)) < 0.003]
        if len(top) > 50:
            clouds.append(top)
    if not clouds:
        raise ValueError("No top face")
    top = np.concatenate(clouds)
    lo, hi = np.percentile(top, [1, 99], axis=0)
    if np.any((hi - lo)[:2] < 0.047) or np.any((hi - lo)[:2] > 0.067):
        raise ValueError("Incomplete or inconsistent cube")
    xyz = (lo + hi) / 2
    xyz[2] = np.median(top[:, 2]) - 0.03
    if not (
        X_MM[0] - 5 < 1000 * xyz[0] < X_MM[1] + 5
        and (
            -45 < 1000 * xyz[1] < Y_MM[1] + 5
            if left
            else Y_MM[0] - 5 < 1000 * xyz[1] < 65
        )
    ):
        raise ValueError("Outside workspace")
    return tuple(xyz.tolist())

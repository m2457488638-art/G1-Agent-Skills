from pathlib import Path
import cv2, numpy as np
from isaaclab.utils.math import matrix_from_quat
from official import CAMERAS


class Rig:
    def __init__(self, path, scene, frame):
        self.path = Path(path)
        self.frame = frame
        self.cams = {name: scene[key] for name, key in CAMERAS.items()}

    def capture(self, ctx, robot, stage):
        frames = {}
        for _ in range(12):
            ctx.render()
        for name, cam in self.cams.items():
            cam.update(0.1, force_recompute=True)
            data = cam.data
            rgb = data.output["rgb"][0, :, :, :3].cpu().numpy().copy()
            depth = (
                data.output["distance_to_image_plane"][0].cpu().numpy().squeeze().copy()
            )
            frames[name] = dict(
                rgb=rgb,
                depth=depth,
                K=data.intrinsic_matrices[0].cpu().numpy().copy(),
                R=self.frame.R.numpy().T
                @ matrix_from_quat(data.quat_w_ros)[0].cpu().numpy(),
                eye=self.frame.local(data.pos_w[0]).cpu().numpy().copy(),
            )
            cv2.imwrite(str(self.path / f"{stage}-{name}.png"), rgb[:, :, ::-1])
            np.savez_compressed(self.path / f"{stage}-{name}.npz", **frames[name])
        return frames

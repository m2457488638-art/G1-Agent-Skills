"""Reusable setup panel. Position changes are explicit scene edits, never grasp targets."""

import omni.ui as ui
import torch
from workspace import X_MM, Y_MM, valid_xy


class Placement:
    def __init__(self, cube, frame):
        self.frame = frame
        self.cube = cube
        self.window = ui.Window("Red Block Setup", width=345, height=160)
        self.sliders = []
        with self.window.frame:
            with ui.VStack(spacing=5):
                for label, low, high in [
                    ("X forward (mm)", *X_MM),
                    ("Y left + / right - (mm)", *Y_MM),
                ]:
                    ui.Label(label, height=20)
                    self.sliders.append(ui.IntSlider(min=low, max=high, height=24))
                self.note = ui.Label("", height=22)
        self.last = None
        self.sync()

    def read(self):
        return tuple(s.model.get_value_as_int() for s in self.sliders)

    def sync(self):
        for s, value in zip(
            self.sliders, self.frame.local(self.cube.data.root_pos_w[0])[:2].tolist()
        ):
            s.model.set_value(round(value * 1000))
        self.last = self.read()

    def enable(self, enabled):
        for s in self.sliders:
            s.enabled = enabled
        self.note.text = (
            "Setup only | grasp requires IK check"
            if enabled
            else "Locked during motion or grasp"
        )

    def update(self):
        x, y = self.read()
        if (x, y) == self.last:
            return False
        self.place(x, y)
        return True

    def place(self, x, y):
        if not valid_xy(x, y):
            self.sync()
            raise ValueError("Position outside setup limits")
        self.cube.write_root_pose_to_sim(self.frame.pose(x, y))
        self.cube.write_root_velocity_to_sim(torch.zeros((1, 6)))
        self.last = (x, y)

import unittest
import numpy as np
import planner
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory


class TargetTest(unittest.TestCase):
    def setUp(self):
        rgb = np.zeros((160, 160, 3), np.uint8)
        rgb[30:130, 30:130, :2] = 255
        rgb[40:120, 40:120] = 0
        self.frame = dict(
            rgb=rgb,
            depth=np.full((160, 160), 0.5),
            K=np.array([[500.0, 0, 80], [0, 500, 80], [0, 0, 1]]),
            R=np.diag([1.0, -1.0, -1.0]),
            eye=np.array([0.3, -0.1, 1.294]),
        )
        self.pick = (0.38, -0.1, 0.824)

    def test_goals(self):
        for g in [
            dict(kind="yellow"),
            dict(kind="pixel", uv=[80, 80]),
            dict(kind="offset", meters=[-0.08, 0]),
        ]:
            np.testing.assert_allclose(
                planner.preview(g, self.frame, self.pick)[0],
                [0.3, -0.1, 0.824],
                atol=0.001,
            )

    def test_obstructed(self):
        self.frame["depth"][70:90, 70:90] = 0.44
        with self.assertRaises(ValueError):
            planner.preview(dict(kind="yellow"), self.frame, self.pick)

    def test_reload(self):
        with TemporaryDirectory() as d, patch.object(
            planner, "SOURCE", Path(d) / "test.py"
        ):
            for x in [0.28, 0.32, 0.9]:
                planner.SOURCE.write_text(f"def plan(*args): return {x},0,.824")
                if x > 0.41:
                    with self.assertRaises(ValueError):
                        planner.preview({}, self.frame, self.pick)
                else:
                    self.assertEqual(
                        planner.preview({}, self.frame, self.pick)[0][0], x
                    )

import unittest
import numpy as np
from localize import locate


class GeometryTest(unittest.TestCase):
    def setUp(self):
        rgb = np.zeros((120, 120, 3), dtype=np.uint8)
        rgb[30:90, 30:90, 0] = 255
        self.frames = {
            "head": dict(
                rgb=rgb,
                depth=np.full((120, 120), 0.5),
                eye=np.array([0.38, -0.15, 1.375]),
                K=np.array([[500.0, 0, 60], [0, 500.0, 60], [0, 0, 1]]),
                R=np.diag([1.0, -1.0, -1.0]),
            )
        }

    def test_center(self):
        np.testing.assert_allclose(
            locate(self.frames, {"head": [40, 45]}), [0.38, -0.15, 0.845], atol=0.001
        )

    def test_background(self):
        with self.assertRaises(ValueError):
            locate(self.frames, {"head": [0, 0]})

    def test_occluded(self):
        with self.assertRaises(ValueError):
            locate(self.frames, {"head": None})

    def test_partial(self):
        self.frames["head"]["depth"][:, :55] = np.inf
        with self.assertRaises(ValueError):
            locate(self.frames, {"head": [65, 50]})

    def test_official_table(self):
        self.frames["head"]["eye"] = np.array([0.33, -0.05, 1.354])
        np.testing.assert_allclose(
            locate(self.frames, {"head": [40, 45]}), [0.33, -0.05, 0.824], atol=0.001
        )

    def test_left_side(self):
        self.frames["head"]["eye"] = np.array([0.39, 0.25, 1.354])
        pixels = {"head": [40, 45]}
        np.testing.assert_allclose(
            locate(self.frames, pixels, left=True), [0.39, 0.25, 0.824], atol=0.001
        )
        with self.assertRaises(ValueError):
            locate(self.frames, pixels)

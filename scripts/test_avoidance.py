import unittest
import numpy as np
from avoidance import Arm, path, clearance


class AvoidanceTest(unittest.TestCase):
    def setUp(self):
        self.model = Arm(
            "right",
            np.deg2rad(
                [
                    [-177, 153],
                    [-129, 91],
                    [-150, 150],
                    [-60, 120],
                    [-113, 113],
                    [-92, 92],
                    [-92, 92],
                ]
            ),
        )
        self.q = np.array([0.0, -0.12, 0, -0.32, 0, 0.32, 0])

    def test_old_wrist_target_rejected(self):
        points = self.model.fk(self.q)[0]
        points[6] = [0.065, 0.008, 0.922]
        self.assertLess(clearance(points).min(), 0)
        with self.assertRaises(ValueError):
            path(self.model, self.q, np.array([0.246, 0.005, 0.925]), 0.0)

    def test_side_approach(self):
        q = self.q
        for x, y, z, yaw in [
            (0.376, -0.17, 0.925, 0),
            (0.33, -0.05, 0.925, 0),
            (0.33, -0.05, 0.885, 0),
            (0.33, -0.05, 0.824, 0),
            (0.33, -0.05, 0.925, 0),
            (0.354, -0.09, 0.925, 0.35),
            (0.246, 0.005, 0.925, np.pi / 2),
            (0.246, 0.005, 0.824, np.pi / 2),
        ]:
            goal = np.array([x, y, z])
            route = path(self.model, q, goal, yaw)
            self.assertLess(np.abs(np.diff(route, axis=0)).max(), 0.007)
            q = route[-1]
            np.testing.assert_allclose(self.model.fk(q)[0][-1], goal, atol=0.004)

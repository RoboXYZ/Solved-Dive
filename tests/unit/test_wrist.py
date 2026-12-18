# SPDX-License-Identifier: GPL-3.0-only
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from solved_dive.control.wrist import aim_target


class WristTest(unittest.TestCase):
    def test_point_and_roll(self):
        a = np.array([0.02, 0.05, 1.1])
        for vector in ([0, 0, -0.2], [0.15, 0, 0], [0.12, -0.07, 0.06]):
            direction = vector / np.linalg.norm(vector)
            for roll in (-90, 0, 90):
                goal = aim_target(
                    Rotation.identity(), a, dict(origin=a, point=a + vector, roll=roll)
                )
                np.testing.assert_allclose(goal.apply([0, 0, 1]), direction, atol=1e-10)
        np.testing.assert_array_equal(a, [0.02, 0.05, 1.1])

    def test_signed_roll(self):
        for sign in [-1, 1]:
            goal = aim_target(
                Rotation.identity(), np.zeros(3), dict(point=[0, 0, 1], roll=sign * 90)
            )
            np.testing.assert_allclose(goal.apply([1, 0, 0]), [0, sign, 0], atol=1e-10)

    def test_invalid_inputs(self):
        for spec in [
            dict(point=[0, 0, 0]),
            dict(point=[0, 0, np.nan]),
            dict(point=[0, 0, 0.1], roll=91),
        ]:
            with self.assertRaises(ValueError):
                aim_target(Rotation.identity(), np.zeros(3), spec)

import unittest

import numpy as np

from robotending_core.approach.whole_arm_approach import JOINT_DAMPING, approach_step, solve_bounded


class WholeArmIKTest(unittest.TestCase):
    def test_box_optimality_including_singular_and_locked_joints(self):
        rng = np.random.default_rng(31)
        for _ in range(80):
            matrix = rng.normal(size=(3, 6))
            matrix[2] = matrix[0] * 0.001
            desired = rng.normal(size=3)
            low = -rng.uniform(0, 0.6, 6)
            high = rng.uniform(0, 0.6, 6)
            low[0] = high[0] = 0.03
            step = solve_bounded(matrix, desired, low, high)
            gradient = matrix.T @ (matrix @ step - desired) + JOINT_DAMPING * step
            np.testing.assert_allclose(step, np.clip(step - gradient, low, high), atol=1e-9)

    def test_weak_range_axis_can_advance_inside_image_tolerance(self):
        q = np.zeros(6)
        features = np.zeros((3, 6))
        features[0, 0], features[2, 0] = 1.0, -0.024
        camera = np.zeros((3, 6))
        camera[2, 0] = 0.024
        step = approach_step(q, q - .02, q + .02, .4, features, camera, np.array([-4., 0.]), 462., .1, 0)
        self.assertIsNotNone(step)
        self.assertGreaterEqual(-features[2] @ step.goal, 0.00035)
        self.assertLessEqual(np.linalg.norm([-4 + 462 * step.goal[0], 0]), 6.5)

    def test_unreachable_range_returns_no_command(self):
        q = np.zeros(6)
        result = approach_step(q, q - .01, q + .01, .4, np.zeros((3, 6)),
                               np.zeros((3, 6)), np.zeros(2), 462., .1, 0)
        self.assertIsNone(result)

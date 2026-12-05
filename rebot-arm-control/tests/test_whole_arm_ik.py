import unittest

import numpy as np

from robot_model import RobotModel
from visual_servo import SERVO_JOINTS
from whole_arm_ik import WholeArmIKSolver


class WholeArmIKTests(unittest.TestCase):
    def setUp(self):
        self.solver = WholeArmIKSolver(RobotModel())
        self.degrees = np.array((0.0, -60.0, -60.0, 0.0, 0.0, 0.0))
        self.limits = {
            "shoulder_pan": (-145, 145), "shoulder_lift": (-170, 0),
            "elbow_flex": (-200, 0), "wrist_flex": (-80, 90),
            "wrist_yaw": (-90, 90), "wrist_roll": (-130, 130),
        }
        self.solver.reset(self.degrees, dict(zip(SERVO_JOINTS, self.degrees)), self.limits)

    def test_full_task_jacobian_matches_numerical_derivative(self):
        q = np.radians(self.degrees)
        transforms, camera = self.solver.camera(q)
        target_position = camera[:3, 3] + np.array((0.03, 0.02, -0.10))
        target_axis = np.array((0.0, 1.0, 0.0))
        analytic = self.solver.task_jacobian(
            camera, target_axis, self.solver.jacobian(transforms, camera[:3, 3])
        )
        numeric = []
        epsilon = 1e-7
        for index in range(6):
            delta = np.zeros(6)
            delta[index] = epsilon
            _t, plus = self.solver.camera(q + delta)
            _t, minus = self.solver.camera(q - delta)
            numeric.append((
                self.solver.task_error(plus, target_position, target_axis)
                - self.solver.task_error(minus, target_position, target_axis)
            ) / (2 * epsilon))
        np.testing.assert_allclose(analytic, np.array(numeric).T, rtol=1e-5, atol=1e-7)

    def test_ik_converges_and_respects_real_driver_and_travel_bounds(self):
        _t, camera = self.solver.camera(np.radians(self.degrees))
        tag_camera = np.array((0.03, 0.02, 0.40))
        tag_base = camera @ np.append(tag_camera, 1.0)
        target_axis = camera[:3, :3] @ (tag_camera / np.linalg.norm(tag_camera))
        target_position = tag_base[:3] - target_axis * 0.25
        result = self.solver.solve(self.degrees, target_position, target_axis, 0.08, 90.0)
        self.assertLess(result.position_error_mm, 0.1)
        self.assertLess(result.aim_error_deg, 0.05)
        lower, upper = self.solver.bounds(self.degrees, 90.0)
        self.assertTrue(np.all(result.q >= lower - 1e-8))
        self.assertTrue(np.all(result.q <= upper + 1e-8))
        self.assertLessEqual(np.max(np.abs(result.q - np.radians(self.degrees))), np.pi / 2 + 1e-8)

    def test_position_only_solves_translation_without_requiring_aim(self):
        _t, camera = self.solver.camera(np.radians(self.degrees))
        target_position = camera[:3, 3] + np.array((0.02, -0.01, 0.04))
        target_axis = -camera[:3, 2]
        result = self.solver.solve(
            self.degrees, target_position, target_axis, 0.08, 90.0,
            position_tolerance_mm=0.1, position_only=True,
        )
        self.assertLess(result.position_error_mm, 0.1)
        self.assertGreater(result.aim_error_deg, 90.0)
        self.assertGreater(result.iterations, 1)
        expected_cost = np.linalg.norm(
            self.solver.task_error(camera, target_position, target_axis)[:3]
        )
        self.assertLess(result.cost, expected_cost)

    def test_dls_solution_reduces_residual_and_respects_delta_bounds(self):
        q = np.radians(self.degrees)
        transforms, camera = self.solver.camera(q)
        target_position = camera[:3, 3] + np.array((0.02, -0.01, 0.04))
        target_axis = np.array((0.2, 0.8, 0.566))
        target_axis /= np.linalg.norm(target_axis)
        error = self.solver.task_error(camera, target_position, target_axis)
        jacobian = self.solver.task_jacobian(
            camera, target_axis, self.solver.jacobian(transforms, camera[:3, 3])
        )
        lower = np.full(6, -0.05)
        upper = np.full(6, 0.05)
        delta = self.solver.bounded_dls(jacobian, -error, 0.08, lower, upper)
        self.assertTrue(np.all(delta >= lower - 1e-10))
        self.assertTrue(np.all(delta <= upper + 1e-10))
        self.assertLess(float(error @ (jacobian @ delta)), 0.0)


if __name__ == "__main__":
    unittest.main()

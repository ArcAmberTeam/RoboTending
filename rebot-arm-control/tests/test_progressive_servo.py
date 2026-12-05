import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from robot_model import RobotModel
from test_whole_arm_servo import projected_measurement
from visual_servo import SERVO_JOINTS, ServoConfig
from whole_arm_ik import IKSolution
from whole_arm_servo import WholeArmServo


class ProgressiveServoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()

    def setUp(self):
        values = (.0983547, -.1639245, -.0109283, .2732076, -.1639245, -.0546415)
        self.observation = {
            f"{joint}.pos": value for joint, value in zip(SERVO_JOINTS, values)
        }
        self.observation["gripper.pos"] = -.0109283
        self.config = ServoConfig.from_dict({
            "servo_mode": "whole_arm", "tag_size_mm": 100.0,
            "target_distance_mm": 250.0, "translation_step_mm": 2.0,
            "step_deg": 0.8, "speed_deg_s": 12.0,
            "max_travel_deg": 45.0, "max_duration_s": 180.0,
        })
        self.directions = {joint: 1.0 for joint in SERVO_JOINTS}
        self.servo = WholeArmServo(self.model)
        self.servo.reset(self.observation)

    def test_failed_fallback_solutions_return_zero_action(self):
        current = np.radians([
            self.observation[f"{joint}.pos"] for joint in SERVO_JOINTS
        ])
        invalid = IKSolution(current, 500.0, 90.0, 10.0, 0)
        measurement = projected_measurement((0.05, 0.03, 0.58), size_mm=100.0)
        with (
            patch.object(self.servo.ik, "bounded_dls", return_value=np.zeros(6)) as dls,
            patch.object(self.servo.ik, "solve", return_value=invalid) as solve,
        ):
            step = self.servo.compute_step(
                self.config, measurement, self.observation, self.directions
            )
        self.assertTrue(dls.called)
        self.assertTrue(solve.called)
        self.assertEqual(step.phase, "unreliable")
        self.assertEqual(step.deltas, {})

    def test_folded_pose_progresses_then_stops_without_wrist_runaway(self):
        positions = {
            f"joint{index}": np.radians(self.observation[f"{motor}.pos"])
            for index, motor in enumerate(SERVO_JOINTS, 1)
        }
        initial_camera = self.servo.camera_transform(
            self.model.forward_kinematics(positions)
        )
        tag_base = np.eye(4)
        tag_base[:3, :3] = initial_camera[:3, :3]
        tag_base[:3, 3] = (initial_camera @ np.r_[.05, .03, .58, 1.0])[:3]
        distances = []
        elapsed = []
        phases = []
        for iteration in range(500):
            raw = np.array([
                self.observation[f"{joint}.pos"] for joint in SERVO_JOINTS
            ])
            transforms, camera = self.servo.ik.camera(np.radians(raw))
            tag_camera = (np.linalg.inv(camera) @ tag_base)[:3, 3]
            rvec, _ = cv2.Rodrigues(camera[:3, :3].T @ initial_camera[:3, :3])
            measurement = projected_measurement(
                tag_camera, size_mm=100.0, rvec=rvec
            )
            direction_camera = tag_camera / np.linalg.norm(tag_camera)
            direction_base = camera[:3, :3] @ direction_camera
            goal_position = tag_base[:3, 3] - direction_base * 0.25
            old_goal_error = np.linalg.norm(goal_position - camera[:3, 3])
            started = time.perf_counter()
            step = self.servo.compute_step(
                self.config, measurement, self.observation, self.directions
            )
            elapsed.append(time.perf_counter() - started)
            distances.append(step.distance_mm)
            phases.append(step.phase)
            if step.phase != "whole_arm":
                self.assertEqual(step.phase, "unreliable", step.message)
                self.assertEqual(step.deltas, {})
                break
            for joint, delta in step.deltas.items():
                self.assertLessEqual(abs(delta), self.config.step_deg + 1e-8)
                self.observation[f"{joint}.pos"] += delta
            raw_after = np.array([
                self.observation[f"{joint}.pos"] for joint in SERVO_JOINTS
            ])
            _transforms, candidate_camera = self.servo.ik.camera(np.radians(raw_after))
            new_goal_error = np.linalg.norm(goal_position - candidate_camera[:3, 3])
            self.assertLess(new_goal_error, old_goal_error)
            self.servo._preview_corners(
                self.config, measurement, tag_base, candidate_camera
            )
            for index, joint in enumerate(SERVO_JOINTS):
                lower, upper = self.servo.joint_limits[joint]
                self.assertLessEqual(lower - 1e-7, raw_after[index])
                self.assertLessEqual(raw_after[index], upper + 1e-7)
                reference = self.servo.reference_raw_degrees[joint]
                self.assertLessEqual(
                    abs(raw_after[index] - reference),
                    self.config.max_travel_deg + 1e-7,
                )
        self.assertGreater(len(phases), 120)
        self.assertEqual(phases[-1], "unreliable")
        # The 20 px visibility reserve may stop motion before the old 80 mm
        # distance milestone. Require real progress and visible arm travel,
        # while preserving the zero-action stop instead of forcing convergence.
        self.assertLess(distances[-1], distances[0] - 60.0)
        arm_travel = max(
            abs(self.observation[f"{joint}.pos"] - self.servo.reference_raw_degrees[joint])
            for joint in SERVO_JOINTS[:3]
        )
        self.assertGreater(arm_travel, 15.0)
        self.assertTrue(all(
            later <= earlier + 1e-6
            for earlier, later in zip(distances, distances[1:])
        ))
        self.assertLess(
            abs(self.observation["wrist_roll.pos"] + .0546415), 2.0
        )
        self.assertLess(float(np.percentile(elapsed, 95)), 1.0 / 12.0)


if __name__ == "__main__":
    unittest.main()

import math
import unittest

import cv2
import numpy as np

from robot_model import MOTOR_TO_URDF, RobotModel, observation_to_urdf
from visual_servo import SERVO_JOINTS, ServoConfig, TagMeasurement
from whole_arm_servo import WholeArmServo, estimate_tag_position


def projected_measurement(tvec, size_mm=50.0, focal=520.0, rvec=None):
    half = size_mm / 2000.0
    object_points = np.array(
        ((-half, half, 0), (half, half, 0),
         (half, -half, 0), (-half, -half, 0)),
        dtype=np.float64,
    )
    camera = np.array(((focal, 0, 320), (0, focal, 240), (0, 0, 1)), dtype=float)
    corners, _ = cv2.projectPoints(
        object_points,
        np.zeros(3) if rvec is None else np.asarray(rvec, dtype=float),
        np.asarray(tvec, dtype=float), camera, None
    )
    corners = corners.reshape(4, 2)
    sides = [
        np.linalg.norm(corners[(index + 1) % 4] - corners[index])
        for index in range(4)
    ]
    return TagMeasurement.from_dict({
        "id": 0,
        "center": tuple(corners.mean(axis=0)),
        "corners": tuple(tuple(point) for point in corners),
        "size_px": float(np.mean(sides)),
        "image_width": 640,
        "image_height": 480,
        "timestamp": 100.0,
    })


class WholeArmServoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()
        cls.servo = WholeArmServo(cls.model)

    def setUp(self):
        self.config = ServoConfig.from_dict({
            "servo_mode": "whole_arm", "step_deg": 0.8,
            "translation_step_mm": 8.0, "max_travel_deg": 90.0,
        })
        bent = (0.0, -60.0, -60.0, 0.0, 0.0, 0.0)
        self.observation = {f"{joint}.pos": value for joint, value in zip(SERVO_JOINTS, bent)}
        self.observation["gripper.pos"] = 0.0
        self.servo.reset(self.observation)

    def test_square_pnp_recovers_known_three_dimensional_position(self):
        expected = np.array((0.08, -0.04, 0.50))
        actual = estimate_tag_position(self.config, projected_measurement(expected))
        np.testing.assert_allclose(actual, expected, atol=1e-8)

    def test_six_joint_step_reduces_camera_target_error_and_respects_cap(self):
        measurement = projected_measurement((0.03, 0.02, 0.40))
        directions = {joint: 1.0 for joint in SERVO_JOINTS}
        step = self.servo.compute_step(
            self.config, measurement, self.observation, directions
        )
        self.assertEqual(step.phase, "whole_arm", step.message)
        self.assertGreaterEqual(len(step.deltas), 3)
        self.assertLessEqual(max(abs(value) for value in step.deltas.values()), 0.8)

        positions = observation_to_urdf(self.observation)
        old_camera = self.servo.camera_transform(self.model.forward_kinematics(positions))
        tag_base = old_camera @ np.append(
            estimate_tag_position(self.config, measurement), 1.0
        )
        for joint in SERVO_JOINTS:
            positions[MOTOR_TO_URDF[joint]] += math.radians(step.deltas.get(joint, 0.0))
        new_camera = self.servo.camera_transform(self.model.forward_kinematics(positions))
        new_tag_camera = np.linalg.inv(new_camera) @ tag_base
        old_error = np.array((0.03, 0.02, 0.15))
        new_error = new_tag_camera[:3] - np.array((0.0, 0.0, 0.25))
        self.assertLess(np.linalg.norm(new_error), np.linalg.norm(old_error))

    def test_action_direction_conversion_does_not_change_raw_motor_motion(self):
        measurement = projected_measurement((0.03, 0.02, 0.40))
        forward = {joint: 1.0 for joint in SERVO_JOINTS}
        inverted = dict(forward, shoulder_pan=-1.0, shoulder_lift=-1.0, wrist_roll=-1.0)
        first = self.servo.compute_step(self.config, measurement, self.observation, forward)
        second = self.servo.compute_step(self.config, measurement, self.observation, inverted)
        for joint in SERVO_JOINTS:
            self.assertAlmostEqual(
                first.deltas.get(joint, 0.0),
                second.deltas.get(joint, 0.0) * inverted[joint],
            )

    def test_distant_tag_from_live_folded_pose_generates_safe_progress(self):
        values = (.0983547, -.1639245, -.0109283, .2732076, -.1639245, -.0546415)
        observation = {f"{joint}.pos": value for joint, value in zip(SERVO_JOINTS, values)}
        observation["gripper.pos"] = -.0109283
        self.servo.reset(observation)
        config = ServoConfig.from_dict({
            "servo_mode": "whole_arm", "tag_size_mm": 100.0,
            "target_distance_mm": 250.0, "translation_step_mm": 2.0,
            "step_deg": 0.8, "max_travel_deg": 45.0,
        })
        step = self.servo.compute_step(
            config, projected_measurement((0.05, 0.03, 0.58), size_mm=100.0),
            observation, {joint: 1.0 for joint in SERVO_JOINTS},
        )
        self.assertEqual(step.phase, "whole_arm", step.message)
        self.assertGreaterEqual(len(step.deltas), 4)
        self.assertLessEqual(
            max(abs(value) for value in step.deltas.values()), 0.8 + 1e-8
        )
        self.assertLess(abs(step.deltas.get("wrist_roll", 0.0)), 0.05)

    def test_missing_corners_small_tag_and_close_target_do_not_move(self):
        measurement = projected_measurement((0.03, 0.02, 0.40))
        without_corners = TagMeasurement.from_dict({
            "id": 0, "center": [400, 300], "size_px": 52,
            "image_width": 640, "image_height": 480, "timestamp": 100.0,
        })
        directions = {joint: 1.0 for joint in SERVO_JOINTS}
        missing = self.servo.compute_step(self.config, without_corners, self.observation, directions)
        self.assertEqual(missing.phase, "unreliable")
        self.assertEqual(missing.deltas, {})
        tiny = TagMeasurement.from_dict({
            "id": 0, "center": measurement.corners[0], "corners": measurement.corners,
            "size_px": 10, "image_width": 640, "image_height": 480, "timestamp": 100.0,
        })
        self.assertEqual(self.servo.compute_step(
            self.config, tiny, self.observation, directions
        ).deltas, {})
        close = self.servo.compute_step(
            self.config, projected_measurement((0.0, 0.0, 0.20)), self.observation, directions
        )
        self.assertEqual(close.phase, "too_close")
        self.assertEqual(close.deltas, {})


if __name__ == "__main__":
    unittest.main()

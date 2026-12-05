import unittest

import cv2
import numpy as np

from robot_model import MOTOR_TO_URDF, RobotModel, observation_to_urdf
from test_whole_arm_servo import projected_measurement
from visual_servo import SERVO_JOINTS, ServoConfig
from whole_arm_servo import WholeArmServo


HARDWARE_LIMITS = {
    "shoulder_pan": (-145, 145), "shoulder_lift": (-170, 0),
    "elbow_flex": (-200, 0), "wrist_flex": (-80, 90),
    "wrist_yaw": (-90, 90), "wrist_roll": (-130, 130),
}


class WholeArmKinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()
        cls.servo = WholeArmServo(cls.model)

    def test_position_jacobian_matches_forward_kinematics_at_bent_pose(self):
        positions = {
            "joint1": 0.20, "joint2": -0.50, "joint3": -0.80,
            "joint4": 0.30, "joint5": -0.40, "joint6": 0.10,
        }
        transforms = self.model.forward_kinematics(positions)
        camera = self.servo.camera_transform(transforms)
        jacobian = self.servo.position_jacobian(transforms, camera[:3, 3])
        epsilon = 1e-7
        for index, motor in enumerate(SERVO_JOINTS):
            name = MOTOR_TO_URDF[motor]
            plus = dict(positions, **{name: positions[name] + epsilon})
            minus = dict(positions, **{name: positions[name] - epsilon})
            plus_point = self.servo.camera_transform(
                self.model.forward_kinematics(plus)
            )[:3, 3]
            minus_point = self.servo.camera_transform(
                self.model.forward_kinematics(minus)
            )[:3, 3]
            np.testing.assert_allclose(
                jacobian[:, index], (plus_point - minus_point) / (2 * epsilon),
                rtol=1e-5, atol=1e-7,
            )

    def test_repeated_whole_arm_steps_converge_for_reachable_spatial_targets(self):
        config = ServoConfig.from_dict({
            "servo_mode": "whole_arm", "step_deg": 0.8,
            "translation_step_mm": 8.0, "max_travel_deg": 90.0,
        })
        for target_distance in (0.30, 0.40, 0.50):
            with self.subTest(target_distance=target_distance):
                bent = (0.0, -60.0, -60.0, 0.0, 0.0, 0.0)
                observation = {
                    f"{joint}.pos": value for joint, value in zip(SERVO_JOINTS, bent)
                }
                observation["gripper.pos"] = 0.0
                self.servo.reset(observation, HARDWARE_LIMITS)
                positions = observation_to_urdf(observation)
                initial_camera = self.servo.camera_transform(
                    self.model.forward_kinematics(positions)
                )
                initial_tag_camera = np.array((0.03, 0.02, target_distance))
                tag_base = initial_camera @ np.append(initial_tag_camera, 1.0)
                target = np.array((0.0, 0.0, config.target_distance_mm / 1000.0))
                initial_error = np.linalg.norm(initial_tag_camera - target)
                directions = {joint: 1.0 for joint in SERVO_JOINTS}
                phases = []
                for _iteration in range(180):
                    camera = self.servo.camera_transform(self.model.forward_kinematics(positions))
                    tag_camera = np.linalg.inv(camera) @ tag_base
                    rvec, _ = cv2.Rodrigues(camera[:3, :3].T @ initial_camera[:3, :3])
                    measurement = projected_measurement(tag_camera[:3], rvec=rvec)
                    step = self.servo.compute_step(config, measurement, observation, directions)
                    phases.append(step.phase)
                    if step.phase == "complete":
                        break
                    self.assertEqual(step.phase, "whole_arm", step.message)
                    for joint, delta in step.deltas.items():
                        self.assertLessEqual(abs(delta), config.step_deg + 1e-8)
                        observation[f"{joint}.pos"] += delta
                    positions = observation_to_urdf(observation)
                    for joint in SERVO_JOINTS:
                        lower, upper = self.servo.joint_limits[joint]
                        self.assertLessEqual(lower - 1e-7, observation[f"{joint}.pos"])
                        self.assertLessEqual(observation[f"{joint}.pos"], upper + 1e-7)
                        self.assertLessEqual(
                            abs(observation[f"{joint}.pos"] - dict(zip(SERVO_JOINTS, bent))[joint]),
                            config.max_travel_deg + 1e-7,
                        )
                camera = self.servo.camera_transform(self.model.forward_kinematics(positions))
                final_tag_camera = np.linalg.inv(camera) @ tag_base
                final_error = np.linalg.norm(final_tag_camera[:3] - target)
                self.assertLess(final_error, initial_error * 0.5)
                self.assertIn("complete", phases)
                self.assertGreater(len(phases), 5)
                cooperative = sum(
                    abs(observation[f"{joint}.pos"] - origin) > 1.0
                    for joint, origin in zip(SERVO_JOINTS, bent)
                )
                self.assertGreaterEqual(cooperative, 4)


if __name__ == "__main__":
    unittest.main()

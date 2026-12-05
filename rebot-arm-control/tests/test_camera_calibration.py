import tempfile
import json
import unittest
from pathlib import Path

import cv2
import numpy as np

from camera_calibration import (
    CameraCalibration,
    calibrate_from_samples,
    calibrate_handeye_transforms,
    calibrate_intrinsics_from_tags,
    estimate_tag_pose,
    load_camera_calibration,
    make_raw_sample,
    save_camera_calibration,
    tag_object_points,
)
from robot_model import RobotModel, compose_transform, observation_to_urdf
from visual_servo import SERVO_JOINTS, ServoConfig, TagMeasurement
from whole_arm_servo import WholeArmServo


class CameraCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.matrix = np.array(((600.0, 0.0, 320.0), (0.0, 610.0, 240.0), (0.0, 0.0, 1.0)))
        self.extrinsic = compose_transform(xyz=(0.03, -0.02, 0.04), rpy=(0.10, -0.20, 0.30))

    def measurement(self, transform, tag_size_mm=50.0):
        config = ServoConfig(tag_size_mm=tag_size_mm)
        rvec, _ = cv2.Rodrigues(transform[:3, :3])
        corners, _ = cv2.projectPoints(
            tag_object_points(config), rvec, transform[:3, 3], self.matrix, np.zeros(5)
        )
        corners = corners.reshape(4, 2)
        sides = [np.linalg.norm(corners[(i + 1) % 4] - corners[i]) for i in range(4)]
        return TagMeasurement.from_dict({
            "id": 0, "center": corners.mean(axis=0).tolist(),
            "corners": corners.tolist(), "size_px": float(np.mean(sides)),
            "image_width": 640, "image_height": 480, "timestamp": 100.0,
        })

    def test_close_tag_can_use_scale_aware_reprojection_limit(self):
        measurement = TagMeasurement.from_dict({
            "id": 0, "center": (318.35, 261.38),
            "corners": ((369.59, 302.62), (268.35, 316.88), (265.73, 219.02), (370.41, 203.60)),
            "size_px": 101.24, "image_width": 640, "image_height": 480, "timestamp": 100.0,
        })
        config = ServoConfig(tag_size_mm=40.0, focal_length_px=462.0)
        with self.assertRaises(ValueError):
            estimate_tag_pose(config, measurement)
        _, position = estimate_tag_pose(config, measurement, max_reprojection_error_px=2.53)
        self.assertAlmostEqual(np.linalg.norm(position), 0.172, delta=0.003)

    def test_shared_extrinsic_is_used_by_servo_and_ik(self):
        calibration = CameraCalibration(self.matrix, np.zeros(5), self.extrinsic, validated=True)
        servo = WholeArmServo(calibration=calibration)
        observation = {f"{joint}.pos": value for joint, value in zip(
            SERVO_JOINTS, (0.0, -60.0, -60.0, 0.0, 0.0, 0.0)
        )}
        observation["gripper.pos"] = 0.0
        transforms = servo.model.forward_kinematics(observation_to_urdf(observation))
        expected = servo.model.tool_frames(transforms)["grasp"] @ self.extrinsic
        np.testing.assert_allclose(servo.camera_transform(transforms), expected, atol=1e-12)
        raw = np.radians([observation[f"{joint}.pos"] for joint in SERVO_JOINTS])
        _transforms, camera = servo.ik.camera(raw)
        np.testing.assert_allclose(camera, expected, atol=1e-12)

    def test_handeye_recovers_known_transform_with_small_residuals(self):
        rng = np.random.default_rng(42)
        tag_base = compose_transform(xyz=(0.40, -0.20, 0.50), rpy=(0.30, 0.20, -0.40))
        base_gripper = []
        camera_tag = []
        inverse_extrinsic = np.linalg.inv(self.extrinsic)
        for _index in range(14):
            bg = compose_transform(
                xyz=rng.uniform((0.15, -0.20, 0.20), (0.35, 0.20, 0.45)),
                rpy=rng.uniform((-0.60, -0.70, -0.80), (0.60, 0.70, 0.80)),
            )
            ct = inverse_extrinsic @ np.linalg.inv(bg) @ tag_base
            base_gripper.append(bg)
            camera_tag.append(ct)
        actual, metrics = calibrate_handeye_transforms(base_gripper, camera_tag)
        np.testing.assert_allclose(actual, self.extrinsic, atol=1e-7)
        self.assertLess(metrics["tag_base_translation_rms_mm"], 1e-4)
        self.assertLess(metrics["tag_base_rotation_rms_deg"], 1e-4)
        self.assertLess(metrics["ax_xb_translation_rms_mm"], 1e-4)
        self.assertLess(metrics["ax_xb_rotation_rms_deg"], 1e-4)

    def test_intrinsics_are_estimated_from_multiple_tag_views(self):
        observation = {f"{joint}.pos": 0.0 for joint in SERVO_JOINTS}
        samples = []
        for index in range(16):
            transform = compose_transform(
                xyz=(-0.10 + 0.025 * (index % 4), -0.07 + 0.045 * (index // 4), 0.42 + 0.025 * (index % 3)),
                rpy=(-0.30 + 0.12 * (index % 5), -0.35 + 0.10 * (index % 7), -0.20 + 0.08 * (index % 6)),
            )
            measurement = self.measurement(transform)
            samples.append(make_raw_sample(observation, measurement, 50.0))
        calibration = calibrate_intrinsics_from_tags(samples)
        np.testing.assert_allclose(calibration.matrix, self.matrix, atol=0.01)
        self.assertLess(calibration.metrics["intrinsics_reprojection_rmse_px"], 1e-4)

    def test_calibration_samples_reject_mixed_tag_families(self):
        from dataclasses import replace

        observation = {f"{joint}.pos": 0.0 for joint in SERVO_JOINTS}
        transform = compose_transform(xyz=(0.0, 0.0, 0.42))
        measurement = self.measurement(transform)
        samples = [make_raw_sample(observation, measurement, 50.0) for _ in range(11)]
        samples.append(make_raw_sample(observation, replace(measurement, family="25h9"), 50.0))
        self.assertEqual(samples[-1]["measurement"]["family"], "25h9")
        with self.assertRaisesRegex(ValueError, "编码家族"):
            calibrate_intrinsics_from_tags(samples)

    def test_validated_calibration_round_trip(self):
        calibration = CameraCalibration(self.matrix, np.zeros(5), self.extrinsic, validated=True)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "camera.json"
            save_camera_calibration(calibration, path)
            actual = load_camera_calibration(path, require_validated=True)
            np.testing.assert_allclose(actual.matrix, self.matrix)
            np.testing.assert_allclose(actual.extrinsic, self.extrinsic)
            self.assertTrue(actual.validated)

    def test_required_calibration_must_exist(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "missing.json"
            self.assertIsNone(load_camera_calibration(path))
            with self.assertRaises(ValueError):
                load_camera_calibration(path, require_validated=True)

    def test_validation_flag_and_extrinsic_cannot_be_inferred(self):
        calibration = CameraCalibration(self.matrix, np.zeros(5), self.extrinsic, validated=True)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "camera.json"
            for flag in ("false", "true", 1, None, False):
                with self.subTest(flag=flag):
                    payload = calibration.to_dict()
                    payload["validated"] = flag
                    path.write_text(json.dumps(payload), encoding="utf-8")
                    with self.assertRaises(ValueError):
                        load_camera_calibration(path, require_validated=True)
            payload = calibration.to_dict()
            del payload["T_aligned_gripper_camera"]
            path.write_text(json.dumps(payload), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_camera_calibration(path, require_validated=True)


if __name__ == "__main__":
    unittest.main()

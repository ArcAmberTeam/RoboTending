import unittest

from visual_servo import ServoConfig, TagMeasurement, compute_servo_step


class VisualServoTests(unittest.TestCase):
    def setUp(self):
        self.config = ServoConfig.from_dict({})

    def measurement(self, x=320.0, y=240.0, size=52.0):
        return TagMeasurement.from_dict(
            {
                "id": 0,
                "center": (x, y),
                "size_px": size,
                "image_width": 640,
                "image_height": 480,
                "timestamp": 100.0,
            }
        )

    def test_config_normalizes_numeric_strings_and_rejects_duplicates(self):
        config = ServoConfig.from_dict({"step_deg": "0.4", "horizontal_sign": "-1"})
        self.assertEqual(config.step_deg, 0.4)
        self.assertEqual(config.horizontal_sign, -1.0)
        with self.assertRaises(ValueError):
            ServoConfig.from_dict({"horizontal_joint": "wrist_flex"})
        with self.assertRaises(ValueError):
            ServoConfig.from_dict({"step_deg": float("nan")})

    def test_distance_uses_physical_tag_size_and_focal_length(self):
        self.assertAlmostEqual(self.measurement(size=104).estimated_distance_mm(self.config), 250.0)
        self.assertAlmostEqual(self.measurement(size=52).estimated_distance_mm(self.config), 500.0)

    def test_off_center_target_aligns_without_approaching(self):
        step = compute_servo_step(self.config, self.measurement(x=400))
        self.assertEqual(step.phase, "align")
        self.assertEqual(step.deltas, {"wrist_yaw": 0.5})
        self.assertNotIn("elbow_flex", step.deltas)

    def test_vertical_error_uses_independent_configured_sign(self):
        config = ServoConfig.from_dict({"vertical_sign": -1})
        step = compute_servo_step(config, self.measurement(y=300))
        self.assertEqual(step.phase, "align")
        self.assertEqual(step.deltas, {"wrist_flex": -0.5})

    def test_centered_distant_target_approaches_with_limited_step(self):
        step = compute_servo_step(self.config, self.measurement())
        self.assertEqual(step.phase, "approach")
        self.assertEqual(step.deltas, {"elbow_flex": 0.5})
        self.assertAlmostEqual(step.distance_mm, 500.0)

    def test_centered_target_at_requested_distance_completes(self):
        step = compute_servo_step(self.config, self.measurement(size=104))
        self.assertEqual(step.phase, "complete")
        self.assertEqual(step.deltas, {})

    def test_too_close_never_generates_retreat(self):
        step = compute_servo_step(self.config, self.measurement(size=156))
        self.assertEqual(step.phase, "too_close")
        self.assertEqual(step.deltas, {})

    def test_tiny_tag_and_bad_measurements_are_rejected(self):
        step = compute_servo_step(self.config, self.measurement(size=10))
        self.assertEqual(step.phase, "unreliable")
        self.assertEqual(step.deltas, {})
        with self.assertRaises(ValueError):
            TagMeasurement.from_dict({"id": 0})


if __name__ == "__main__":
    unittest.main()

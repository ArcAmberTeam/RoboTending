import unittest
from collection_quality import validate_static_capture
from visual_servo import SERVO_JOINTS


class CollectionQualityTests(unittest.TestCase):
    def history(self):
        return [(9 + i / 10, {f"{j}.pos": 0.0 for j in SERVO_JOINTS}) for i in range(11)]

    def test_static_window_accepted(self):
        validate_static_capture(self.history(), 9.9, 10.05, [])

    def test_stale_frame_rejected(self):
        with self.assertRaises(ValueError):
            validate_static_capture(self.history(), 9, 10.05, [])

    def test_stale_feedback_rejected(self):
        with self.assertRaises(ValueError):
            validate_static_capture(self.history(), 10.3, 10.4, [])

    def test_slow_drift_rejected(self):
        history = self.history()
        for index, (_, pose) in enumerate(history):
            pose['wrist_roll.pos'] = index * 0.04
        with self.assertRaises(ValueError):
            validate_static_capture(history, 9.9, 10.05, [])

    def test_feedback_gap_rejected(self):
        with self.assertRaises(ValueError):
            validate_static_capture(self.history()[:3] + self.history()[6:], 9.9, 10.05, [])

    def test_duplicate_pose_rejected(self):
        with self.assertRaises(ValueError):
            validate_static_capture(self.history(), 9.9, 10.05, [{'observation': self.history()[0][1]}])

    def test_nonfinite_pose_rejected(self):
        history = self.history()
        history[-1][1]['wrist_roll.pos'] = float('nan')
        with self.assertRaises(ValueError):
            validate_static_capture(history, 9.9, 10.05, [])

    def test_frame_outside_static_window_rejected(self):
        with self.assertRaises(ValueError):
            validate_static_capture(self.history(), 10.2, 10.2, [])

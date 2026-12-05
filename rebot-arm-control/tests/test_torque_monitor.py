import unittest

from torque_monitor import TorqueMonitor


class TorqueMonitorTests(unittest.TestCase):
    def setUp(self):
        self.monitor = TorqueMonitor(
            ("joint",), alpha=0.2, baseline_duration=2.0, max_baseline_drift_deg=2.0
        )

    def test_filters_finite_torque_without_creating_a_baseline(self):
        self.assertIsNone(self.monitor.update({"joint.torque": 1.0}, 0.0))
        self.assertIsNone(self.monitor.update({"joint.torque": 3.0}, 0.1))
        snapshot = self.monitor.snapshot(0.1)
        self.assertEqual(snapshot["raw"]["joint"], 3.0)
        self.assertAlmostEqual(snapshot["filtered"]["joint"], 1.4)
        self.assertFalse(snapshot["available"])
        self.assertEqual(snapshot["load"], {})

    def test_stationary_baseline_uses_all_samples_and_reports_load(self):
        self.monitor.alpha = 1.0
        self.monitor.start_baseline()
        for now, torque in ((0.0, 1.0), (1.0, 2.0)):
            self.assertIsNone(
                self.monitor.update({"joint.pos": 10.0, "joint.torque": torque}, now)
            )
        result = self.monitor.update({"joint.pos": 10.5, "joint.torque": 3.0}, 2.0)
        self.assertEqual(result, "completed")
        snapshot = self.monitor.snapshot(2.0)
        self.assertTrue(snapshot["available"])
        self.assertFalse(snapshot["collecting"])
        self.assertEqual(snapshot["baseline"]["joint"], 2.0)
        self.assertEqual(snapshot["load"]["joint"], 1.0)

    def test_pose_drift_cancels_sampling(self):
        self.monitor.start_baseline()
        self.monitor.update({"joint.pos": 10.0, "joint.torque": 1.0}, 0.0)
        result = self.monitor.update({"joint.pos": 12.1, "joint.torque": 1.2}, 0.1)
        self.assertEqual(result, "error")
        self.assertFalse(self.monitor.collecting)
        self.assertFalse(self.monitor.has_baseline)
        self.assertIn("姿态变化", self.monitor.last_error)

    def test_incomplete_or_non_finite_feedback_cannot_create_baseline(self):
        self.monitor.start_baseline()
        self.monitor.update({"joint.pos": 0.0, "joint.torque": float("nan")}, 0.0)
        result = self.monitor.update({"joint.pos": 0.0}, 2.0)
        self.assertEqual(result, "error")
        snapshot = self.monitor.snapshot(2.0)
        self.assertFalse(snapshot["available"])
        self.assertEqual(snapshot["raw"], {})
        self.assertEqual(snapshot["filtered"], {})

    def test_cancel_preserves_and_clear_removes_existing_baseline(self):
        self.monitor.alpha = 1.0
        self.monitor.start_baseline()
        self.monitor.update({"joint.pos": 0.0, "joint.torque": 4.0}, 0.0)
        self.monitor.update({"joint.pos": 0.0, "joint.torque": 4.0}, 2.0)
        self.monitor.start_baseline()
        self.monitor.cancel_baseline()
        self.assertTrue(self.monitor.has_baseline)
        self.monitor.clear_baseline()
        self.assertFalse(self.monitor.has_baseline)
        self.assertEqual(self.monitor.snapshot(3.0)["load"], {})

    def test_reset_filter_discards_history_but_preserves_baseline(self):
        self.monitor.alpha = 1.0
        self.monitor.start_baseline()
        self.monitor.update({"joint.pos": 0.0, "joint.torque": 2.0}, 0.0)
        self.monitor.update({"joint.pos": 0.0, "joint.torque": 2.0}, 2.0)
        self.monitor.update({"joint.pos": 0.0, "joint.torque": 14.0}, 3.0)

        self.monitor.reset_filter()
        snapshot = self.monitor.snapshot(3.0)
        self.assertEqual(snapshot["raw"], {})
        self.assertEqual(snapshot["filtered"], {})
        self.assertTrue(snapshot["available"])
        self.assertEqual(snapshot["baseline"]["joint"], 2.0)

        self.monitor.update({"joint.pos": 0.0, "joint.torque": 2.0}, 4.0)
        self.assertEqual(self.monitor.snapshot(4.0)["load"]["joint"], 0.0)


if __name__ == "__main__":
    unittest.main()

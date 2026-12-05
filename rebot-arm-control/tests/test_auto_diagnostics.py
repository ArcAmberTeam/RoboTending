import math
import queue
import time
import unittest
from dataclasses import asdict

from controller import ArmController
from test_controller import FakeLeader, FakeRobot
from test_whole_arm_controller import FakeWholeArmServo
from visual_servo import ServoConfig


class AutoDiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.events = queue.Queue()
        self.controller = ArmController(self.events)
        self.controller.leader = FakeLeader()
        self.controller.robot = FakeRobot()
        self.controller.state = "connected"
        self.controller._whole_arm_servo = FakeWholeArmServo()
        self.config = ServoConfig.from_dict({
            "servo_mode": "whole_arm", "step_deg": 0.8,
            "speed_deg_s": 12.0, "max_travel_deg": 45.0,
        })

    def target(self, age=0.0):
        return {
            "id": 0, "family": "25h9", "center": (400.0, 300.0),
            "size_px": 40.0, "image_width": 640, "image_height": 480,
            "corners": ((380, 280), (420, 280), (420, 320), (380, 320)),
            "timestamp": time.monotonic() - age,
        }

    def statuses(self):
        events = []
        while not self.events.empty():
            event = self.events.get_nowait()
            if event["type"] == "auto_status":
                events.append(event)
        return events

    def start(self):
        self.controller._set_vision_target(self.target())
        self.controller._start_auto({
            "developer": True, "tag_id": 0, "command_id": "AUTO-DIAG-0001",
            "config": asdict(self.config),
        })
        self.assertTrue(self.controller.auto_tracking)

    def test_real_step_publishes_solver_time_and_finite_vision_age(self):
        self.start()
        self.controller._tick(send_action=True)
        status = self.statuses()[-1]
        self.assertEqual(status["phase"], "whole_arm")
        self.assertEqual(status["mode"], "tag")
        self.assertEqual(status["request_id"], "AUTO-DIAG-0001")
        self.assertGreaterEqual(status["solver_ms"], 0.0)
        self.assertTrue(math.isfinite(status["solver_ms"]))
        self.assertGreaterEqual(status["vision_age_ms"], 0.0)
        self.assertLess(status["vision_age_ms"], 650.0)
        self.assertTrue(math.isfinite(status["vision_age_ms"]))
        self.assertTrue(status["deltas"])
        self.assertTrue(math.isfinite(self.controller.auto_vision_age_ms))

    def test_stale_target_still_holds_and_reports_actual_age(self):
        self.start()
        self.controller._set_vision_target(self.target(age=1.0))
        self.controller._tick(send_action=True)
        status = self.statuses()[-1]
        self.assertEqual(status["phase"], "lost")
        self.assertIn("视觉数据已过期", status["message"])
        self.assertGreaterEqual(status["vision_age_ms"], 650.0)
        self.assertTrue(math.isfinite(status["vision_age_ms"]))
        self.assertFalse(self.controller.auto_tracking)
        self.assertIsNone(self.controller.auto_vision_age_ms)
        self.assertEqual(self.controller.auto_solver_ms, 0.0)
        self.assertEqual(len(self.controller.robot.actions), 1)
        self.assertEqual(self.controller.robot.safe_zero_calls, [])

if __name__ == "__main__":
    unittest.main()

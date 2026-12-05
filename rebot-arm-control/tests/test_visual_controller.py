import queue
import time
import unittest
from dataclasses import asdict

from controller import ArmController, JOINTS
from test_controller import FakeLeader, FakeRobot
from visual_servo import ServoConfig


class VisualControllerTests(unittest.TestCase):
    def setUp(self):
        self.events = queue.Queue()
        self.controller = ArmController(self.events)
        self.leader = FakeLeader()
        self.robot = FakeRobot()
        self.controller.leader = self.leader
        self.controller.robot = self.robot
        self.controller.state = "connected"
        self.config = ServoConfig.from_dict({})

    def target(self, x=400.0, y=240.0, size=52.0, age=0.0):
        return {
            "id": 0,
            "center": (x, y),
            "size_px": size,
            "image_width": 640,
            "image_height": 480,
            "timestamp": time.monotonic() - age,
        }

    def start(self, target=None):
        self.controller._set_vision_target(self.target() if target is None else target)
        self.controller._start_auto({
                "developer": True,
                "tag_id": 0,
                "command_id": "AUTO-TEST-0001",
                "config": asdict(self.config),
            },
        )

    def test_start_requires_developer_mode_and_matching_fresh_target(self):
        self.controller._start_auto({"developer": False, "tag_id": 0, "config": asdict(self.config)},
        )
        self.assertFalse(self.controller.auto_tracking)
        self.controller.auto_measurement = None
        self.controller._start_auto({"developer": True, "tag_id": 0, "config": asdict(self.config)},
        )
        self.assertFalse(self.controller.auto_tracking)
        self.start(target=self.target(age=2.0))
        self.assertFalse(self.controller.auto_tracking)
        self.start()
        self.assertTrue(self.controller.auto_tracking)
        self.assertEqual(self.controller.state, "auto_track")

    def test_servo_action_is_complete_and_does_not_copy_leader(self):
        self.start()
        self.controller._tick(send_action=True)
        self.assertEqual(len(self.robot.actions), 1)
        action = self.robot.actions[0]
        self.assertEqual(set(action), {f"{joint}.pos" for joint in JOINTS})
        self.assertAlmostEqual(action["wrist_yaw.pos"], 0.5)
        self.assertAlmostEqual(action["gripper.pos"], 0.0)
        self.assertNotEqual(action.get("wrist_roll.pos"), self.leader.action["wrist_roll.pos"])
        self.assertEqual(self.robot.config.pos_vel_velocity, 8.0)
        self.assertEqual(self.robot.config.max_relative_target, 0.625)

    def test_target_loss_holds_pose_without_homing(self):
        self.start()
        self.controller._set_vision_target(None)
        self.controller._tick(send_action=True)
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.controller.state, "connected")
        self.assertEqual(len(self.robot.actions), 1)
        self.assertEqual(set(self.robot.actions[0]), {f"{joint}.pos" for joint in JOINTS})
        self.assertEqual(self.robot.safe_zero_calls, [])
        self.controller._tick(send_action=False)
        self.assertEqual(len(self.robot.actions), 1)

    def test_completion_and_user_stop_restore_direct_drive_settings(self):
        self.controller._set_params(
            {
                "speed": 30,
                "fps": 50,
                "max_relative": 2,
                "control_mode": "direct",
                "drive_speed": 180,
            }
        )
        self.start()
        self.controller._set_vision_target(self.target(x=320, size=104))
        self.controller._tick(send_action=True)
        self.assertEqual(self.controller.state, "connected")
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.robot.config.pos_vel_velocity, 180.0)
        self.assertIsNone(self.robot.config.max_relative_target)

        self.start()
        self.controller._handle_command("auto_stop", {})
        self.assertEqual(self.controller.state, "connected")
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.robot.safe_zero_calls, [])

    def test_overload_locks_visual_servo_and_restores_configuration(self):
        self.start()
        self.robot.observation["shoulder_lift.torque"] = 12.0
        self.controller._tick(send_action=True)
        self.assertEqual(self.controller.state, "overload")
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(len(self.robot.actions), 1)
        self.assertEqual(self.robot.safe_zero_calls, [])
        self.assertEqual(self.robot.config.pos_vel_velocity, 15.0)
        self.assertEqual(self.robot.config.max_relative_target, 1.0)

    def test_travel_limit_stops_instead_of_sending_larger_target(self):
        self.config = ServoConfig.from_dict({"max_travel_deg": 5.0})
        self.start()
        self.robot.observation["wrist_yaw.pos"] = 10.0
        self.controller._tick(send_action=True)
        self.assertEqual(self.controller.state, "connected")
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(len(self.robot.actions), 1)
        hold = self.robot.actions[0]
        self.assertEqual(hold["wrist_yaw.pos"], 10.0)

    def test_camera_close_clears_target_and_prevents_start(self):
        self.controller._set_vision_target(self.target())
        self.controller._handle_command("vision_target", {"target": None})
        self.assertIsNone(self.controller.auto_measurement)
        self.controller._start_auto({"developer": True, "tag_id": 0, "config": asdict(self.config)},
        )
        self.assertFalse(self.controller.auto_tracking)

    def test_invalid_target_invalidates_previous_measurement(self):
        for active in (False, True):
            with self.subTest(active=active):
                if active:
                    self.start()
                else:
                    self.controller._set_vision_target(self.target())
                self.controller._set_vision_target({"id": 0})
                self.assertIsNone(self.controller.auto_measurement)
                self.assertFalse(self.controller.auto_tracking)
                self.controller._start_auto({
                    "developer": True, "tag_id": 0, "config": asdict(self.config),
                })
                self.assertFalse(self.controller.auto_tracking)


if __name__ == "__main__":
    unittest.main()

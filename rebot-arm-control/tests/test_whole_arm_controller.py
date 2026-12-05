import queue
import time
import unittest
from dataclasses import asdict
from unittest.mock import patch

from controller import ArmController, JOINTS
from test_controller import FakeLeader, FakeRobot
from visual_servo import SERVO_JOINTS, ServoConfig, ServoStep


class FakeWholeArmServo:
    def __init__(self):
        self.calls = []

    def compute_step(self, config, measurement, observation, directions):
        self.calls.append((config, measurement, dict(observation), dict(directions)))
        deltas = {joint: 0.05 * (index + 1) for index, joint in enumerate(SERVO_JOINTS)}
        return ServoStep("whole_arm", deltas, 500.0, 0.1, 0.1, "测试整臂步")


class FailingWholeArmServo:
    def compute_step(self, *_args):
        raise ValueError("测试模型或角点异常")


class WholeArmControllerTests(unittest.TestCase):
    def setUp(self):
        self.events = queue.Queue()
        self.controller = ArmController(self.events)
        self.leader = FakeLeader()
        self.robot = FakeRobot()
        self.controller.leader = self.leader
        self.controller.robot = self.robot
        self.controller.state = "connected"
        self.solver = FakeWholeArmServo()
        self.controller._whole_arm_servo = self.solver
        self.config = ServoConfig.from_dict({
            "servo_mode": "whole_arm", "step_deg": 0.8,
            "speed_deg_s": 12.0, "max_travel_deg": 45.0,
        })

    def target(self, corners=True):
        target = {
            "id": 0, "center": (400.0, 300.0), "size_px": 40.0,
            "image_width": 640, "image_height": 480,
            "timestamp": time.monotonic(),
        }
        if corners:
            target["corners"] = ((380, 280), (420, 280), (420, 320), (380, 320))
        return target

    def start(self, corners=True):
        self.controller._set_vision_target(self.target(corners=corners))
        self.controller._start_auto({
            "developer": True, "tag_id": 0, "command_id": "AUTO-WHOLE-0001",
            "config": asdict(self.config),
        })

    def test_whole_arm_uses_observation_and_sends_all_six_cooperative_deltas(self):
        self.start()
        self.assertTrue(self.controller.auto_tracking)
        self.assertEqual(len(self.solver.calls), 1)
        self.controller._tick(send_action=True)
        self.assertEqual(len(self.solver.calls), 2)
        self.assertEqual(len(self.robot.actions), 1)
        action = self.robot.actions[0]
        self.assertEqual(set(action), {f"{joint}.pos" for joint in JOINTS})
        for index, joint in enumerate(SERVO_JOINTS, 1):
            expected = self.robot.observation[f"{joint}.pos"] / self.robot.config.joint_directions[joint]
            self.assertAlmostEqual(action[f"{joint}.pos"], expected + index * 0.05)
        self.assertNotIn("gripper", self.solver.calls[-1][0].horizontal_joint)
        self.assertEqual(self.robot.config.pos_vel_velocity, 12.0)
        self.assertEqual(self.robot.config.max_relative_target, 1.0)

    def test_auto_rate_does_not_replace_driver_speed_limit(self):
        self.config = ServoConfig.from_dict({
            "servo_mode": "whole_arm", "step_deg": 0.8,
            "speed_deg_s": 20.0, "max_travel_deg": 45.0,
        })
        self.start()
        self.assertEqual(self.robot.config.pos_vel_velocity, 20.0)
        self.assertEqual(self.robot.config.max_relative_target, 1.0)
        timeouts = []

        class EmptyQueue:
            def get(self, timeout):
                timeouts.append(timeout)
                raise queue.Empty()

        self.controller.commands = EmptyQueue()
        self.controller._wait_for_next_tick(time.perf_counter())
        self.assertEqual(len(timeouts), 1)
        self.assertAlmostEqual(timeouts[0], 1.0 / 30.0, delta=0.01)

    def test_missing_corners_blocks_before_solver_or_motion(self):
        self.start(corners=False)
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.controller.state, "connected")
        self.assertEqual(self.solver.calls, [])
        self.assertEqual(self.robot.actions, [])

    def test_slow_startup_solver_cannot_arm_with_expired_measurement(self):
        clock = [100.0]
        original = self.solver.compute_step

        def slow_step(*args):
            clock[0] += 0.7
            return original(*args)

        with patch("controller.time.monotonic", side_effect=lambda: clock[0]):
            self.solver.compute_step = slow_step
            self.start()
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.robot.actions, [])

    def test_slow_runtime_solver_holds_fresh_pose_without_sending_stale_step(self):
        clock = [100.0]
        with patch("controller.time.monotonic", side_effect=lambda: clock[0]):
            self.start()
            original = self.solver.compute_step

            def slow_step(*args):
                clock[0] += 0.7
                self.robot.observation["wrist_yaw.pos"] = 3.0
                return original(*args)

            self.solver.compute_step = slow_step
            self.controller._tick(send_action=True)
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(len(self.robot.actions), 1)
        self.assertEqual(self.robot.actions[0], self.controller._observation_to_action(self.robot.observation))
        statuses = [event for event in self.events.queue if event["type"] == "auto_status"]
        self.assertEqual(statuses[-1]["phase"], "lost")
        self.assertAlmostEqual(statuses[-1]["vision_age_ms"], 700.0)

    def test_runtime_deadline_is_checked_again_after_solving(self):
        clock = [100.0]
        with patch("controller.time.monotonic", side_effect=lambda: clock[0]):
            self.start()
            self.controller.auto_started_at = 40.1
            original = self.solver.compute_step

            def slow_step(*args):
                clock[0] += 0.2
                return original(*args)

            self.solver.compute_step = slow_step
            self.controller._tick(send_action=True)
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.robot.actions, [self.controller._observation_to_action(self.robot.observation)])

    def test_missing_calibration_blocks_hardware_start(self):
        from pathlib import Path
        import tempfile
        from camera_calibration import load_camera_calibration

        self.controller._whole_arm_servo = None
        with tempfile.TemporaryDirectory() as directory:
            missing = Path(directory) / "missing.json"
            with patch("camera_calibration.load_camera_calibration", side_effect=lambda **kwargs: load_camera_calibration(missing, **kwargs)):
                self.start()
        self.assertFalse(self.controller.auto_tracking)
        self.assertIsNone(self.controller._whole_arm_servo)
        self.assertEqual(self.robot.actions, [])

    def test_start_and_runtime_solver_failures_never_send_bad_motion(self):
        self.controller._whole_arm_servo = FailingWholeArmServo()
        self.start()
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.robot.actions, [])

        self.controller._whole_arm_servo = self.solver
        self.start()
        self.controller._whole_arm_servo = FailingWholeArmServo()
        self.controller._tick(send_action=True)
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.controller.state, "connected")
        self.assertEqual(len(self.robot.actions), 1)
        self.assertEqual(set(self.robot.actions[0]), {f"{joint}.pos" for joint in JOINTS})

    def test_travel_and_hardware_limits_hold_instead_of_large_step(self):
        self.config = ServoConfig.from_dict({"servo_mode": "whole_arm", "max_travel_deg": 5.0})
        self.start()
        self.robot.observation["shoulder_pan.pos"] = 10.0
        self.controller._tick(send_action=True)
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.robot.actions[0]["shoulder_pan.pos"], 10.0)

        self.controller.auto_measurement = None
        self.start()
        self.robot.config.joint_limits = {"shoulder_pan": (-90.0, 90.0)}
        self.robot.observation["shoulder_pan.pos"] = 91.0
        self.controller._tick(send_action=True)
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.robot.actions[-1]["shoulder_pan.pos"], 91.0)

    def test_overload_still_locks_and_requires_confirmed_home(self):
        self.start()
        self.robot.observation["shoulder_lift.torque"] = 12.0
        self.controller._tick(send_action=True)
        self.assertEqual(self.controller.state, "overload")
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(len(self.robot.actions), 1)
        self.assertEqual(self.robot.safe_zero_calls, [])
        self.controller._start_auto({
            "developer": True, "tag_id": 0, "config": asdict(self.config),
        })
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.controller.state, "overload")


if __name__ == "__main__":
    unittest.main()

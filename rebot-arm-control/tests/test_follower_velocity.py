"""Verify real Follower velocity forwarding with fake motors and no serial I/O."""

import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from lerobot_robot_seeed_b601.config_seeed_b601_dm_follower import SeeedB601DMFollowerConfig
from lerobot_robot_seeed_b601.seeed_b601_dm_follower import SeeedB601DMFollower


class FakeMotor:
    def __init__(self):
        self.state = SimpleNamespace(pos=0.0, vel=0.0, torq=0.0, t_mos=25.0)
        self.commands = []
        self.feedback_requests = 0

    def request_feedback(self):
        self.feedback_requests += 1

    def get_state(self):
        return self.state

    def send_pos_vel(self, pos, vlim):
        self.commands.append(("pos_vel", pos, vlim))

    def send_force_pos(self, pos, vlim, ratio):
        self.commands.append(("force_pos", pos, vlim, ratio))


class FakeBus:
    def __init__(self):
        self.poll_calls = 0

    def poll_feedback_once(self):
        self.poll_calls += 1


class FollowerVelocityTests(unittest.TestCase):
    def make_robot(self, speed):
        config = SeeedB601DMFollowerConfig(
            port="/dev/null",
            id="velocity-unit-test",
            can_adapter="damiao",
            pos_vel_velocity=float(speed),
            max_relative_target=None,
        )
        robot = SeeedB601DMFollower(config)
        robot.bus = FakeBus()
        robot.motors = {name: FakeMotor() for name in robot.motor_names}
        return robot

    def send_zero_action(self, robot):
        action = {f"{name}.pos": 0.0 for name in robot.motor_names}
        robot.send_action(action)

    def assert_velocity(self, robot, speed):
        expected = math.radians(speed)
        for name, motor in robot.motors.items():
            command = motor.commands[-1]
            expected_mode = "force_pos" if name == "gripper" else "pos_vel"
            self.assertEqual(command[0], expected_mode, name)
            self.assertAlmostEqual(command[2], expected, places=6, msg=name)

    def test_every_joint_uses_updated_scalar_velocity(self):
        robot = self.make_robot(15.0)
        self.send_zero_action(robot)
        self.assert_velocity(robot, 15.0)

        robot.config.pos_vel_velocity = 45.0
        self.send_zero_action(robot)
        self.assert_velocity(robot, 45.0)

    def test_observation_temperatures_are_reused_until_stale(self):
        robot = self.make_robot(15.0)
        robot.get_observation()
        self.assertEqual(robot.bus.poll_calls, 1)
        with patch(
            "lerobot_robot_seeed_b601.seeed_b601_follower.time.perf_counter",
            return_value=robot._temperature_cache_at + 0.05,
        ):
            self.send_zero_action(robot)
        self.assertEqual(robot.bus.poll_calls, 1)
        self.assertTrue(all(motor.feedback_requests == 1 for motor in robot.motors.values()))

        with patch(
            "lerobot_robot_seeed_b601.seeed_b601_follower.time.perf_counter",
            return_value=robot._temperature_cache_at + 0.11,
        ):
            self.send_zero_action(robot)
        self.assertEqual(robot.bus.poll_calls, 2)
        self.assertTrue(all(motor.feedback_requests == 2 for motor in robot.motors.values()))

    def test_cached_overheat_still_aborts_before_commands(self):
        robot = self.make_robot(15.0)
        robot.motors["shoulder_pan"].state.t_mos = 101.0
        robot.get_observation()
        with patch(
            "lerobot_robot_seeed_b601.seeed_b601_follower.time.perf_counter",
            return_value=robot._temperature_cache_at + 0.05,
        ):
            with self.assertRaises(KeyboardInterrupt):
                self.send_zero_action(robot)
        self.assertEqual(robot.bus.poll_calls, 1)
        self.assertTrue(all(not motor.commands for motor in robot.motors.values()))


if __name__ == "__main__":
    unittest.main()

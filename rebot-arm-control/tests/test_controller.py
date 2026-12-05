import queue
import unittest
from types import SimpleNamespace

from controller import ArmController, JOINTS


class FakeBus:
    def __init__(self):
        self.disable_calls = 0

    def disable_all(self):
        self.disable_calls += 1


class FakeLeader:
    def __init__(self):
        self.is_connected = True
        self.disconnect_calls = 0
        self.action = {"wrist_roll.pos": 2.5}

    def get_action(self):
        return dict(self.action)

    def disconnect(self):
        self.disconnect_calls += 1
        self.is_connected = False


class FakeRobot:
    def __init__(self, connected=True):
        self.is_connected = connected
        directions = {joint: 1.0 for joint in JOINTS}
        directions.update({"wrist_roll": -1.0, "gripper": -6.0})
        self.config = SimpleNamespace(
            pos_vel_velocity=15.0,
            max_relative_target=1.0,
            joint_directions=directions,
        )
        self.bus = FakeBus()
        self._emergency_disable_requested = False
        self._skip_safe_zero_on_disconnect = False
        self.safe_zero_calls = []
        self.disable_calls = 0
        self.disconnect_calls = 0
        self.actions = []
        self.observation = {f"{joint}.pos": 0.0 for joint in JOINTS}
        self.observation["wrist_roll.pos"] = -2.0
        self.observation.update({f"{joint}.torque": 0.0 for joint in JOINTS})

    def get_observation(self):
        return dict(self.observation)

    def send_action(self, action):
        self.actions.append(action)

    def safe_zero(self, exit_on_complete=False):
        self.safe_zero_calls.append(
            {
                "speed": self.config.pos_vel_velocity,
                "max_relative": self.config.max_relative_target,
                "exit_on_complete": exit_on_complete,
            }
        )

    def disable_torque(self):
        self.disable_calls += 1

    def disconnect(self):
        self.disconnect_calls += 1
        if not self._skip_safe_zero_on_disconnect and not self._emergency_disable_requested:
            try:
                self.safe_zero()
            except Exception:
                pass  # Matches the plug-in's cleanup-on-disconnect behavior.
        self.is_connected = False


class FakeMotor:
    def __init__(self):
        self.zero_calls = 0

    def set_zero_position(self):
        self.zero_calls += 1


class FakeCalibrationBus(FakeBus):
    def __init__(self):
        super().__init__()
        self.unlocked = []
        self.origins = []

    def unlock(self, motor_id):
        self.unlocked.append(motor_id)

    def set_origin_point(self, motor_id):
        self.origins.append(motor_id)


class FakeCalibrationFollower(FakeRobot):
    def __init__(self):
        super().__init__(connected=False)
        self.connect_calibrate_arg = None
        self.saved = False
        names = (
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_yaw",
            "wrist_roll",
            "gripper",
        )
        self.motors = {name: FakeMotor() for name in names}
        self.config.motor_can_ids = {name: (index, index + 16) for index, name in enumerate(names, 1)}

    def connect(self, calibrate=True):
        self.connect_calibrate_arg = calibrate
        self.is_connected = True

    def _save_calibration(self):
        self.saved = True


class FakeCalibrationLeader(FakeLeader):
    def __init__(self):
        super().__init__()
        self.is_connected = False
        self.connect_calibrate_arg = None
        self.saved = False
        self.bus = FakeCalibrationBus()
        self.config = SimpleNamespace(
            joint_ids={
                "shoulder_pan": 0,
                "shoulder_lift": 1,
                "elbow_flex": 2,
                "wrist_flex": 3,
                "wrist_yaw": 4,
                "wrist_roll": 5,
                "gripper": 6,
            }
        )

    def connect(self, calibrate=True):
        self.connect_calibrate_arg = calibrate
        self.is_connected = True

    def _save_calibration(self):
        self.saved = True


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.events = queue.Queue()
        self.controller = ArmController(self.events)
        self.leader = FakeLeader()
        self.robot = FakeRobot()
        self.controller.leader = self.leader
        self.controller.robot = self.robot
        self.controller.state = "connected"

    def _require_lerobot(self):
        try:
            import lerobot.motors  # noqa: F401
        except ImportError:
            self.skipTest("LeRobot is only required for calibration type validation")

    def test_monitoring_rejects_visual_motion_commands(self):
        for command in ("auto_start", "candidate_start"):
            self.controller._handle_command(command, {"developer": True, "confirmed": True})
        self.assertFalse(self.controller.auto_tracking)
        self.assertEqual(self.controller.state, "connected")
        self.assertEqual(self.robot.actions, [])

    def test_baseline_sampling_blocks_motion_until_cancelled(self):
        self.controller._start_torque_baseline()
        self.assertTrue(self.controller.torque_monitor.collecting)
        self.controller._start_teleop()
        self.assertFalse(self.controller.teleoping)
        self.assertEqual(self.controller.state, "connected")
        self.controller._home_command()
        self.assertEqual(self.robot.safe_zero_calls, [])

        self.controller._cancel_torque_baseline()
        self.assertFalse(self.controller.torque_monitor.collecting)
        self.controller._start_teleop()
        self.assertTrue(self.controller.teleoping)
        self.assertEqual(self.controller.state, "teleop")

    def test_torque_below_either_overload_sign_does_not_lock(self):
        self.controller.teleoping = True
        self.controller.state = "teleop"
        self.robot.observation["shoulder_lift.torque"] = 11.99
        self.robot.observation["wrist_roll.torque"] = -11.99
        self.controller._tick(send_action=True)
        self.assertEqual(self.controller.state, "teleop")
        self.assertIsNone(self.controller.overload_info)
        self.assertEqual(self.robot.actions, [{"wrist_roll.pos": 2.5}])

    def test_negative_overload_holds_pose_and_waits_for_confirmed_home(self):
        self.controller.teleoping = True
        self.controller.state = "teleop"
        self.robot.observation["shoulder_lift.torque"] = -12.0
        self.controller._tick(send_action=True)

        self.assertEqual(self.controller.state, "overload")
        self.assertFalse(self.controller.teleoping)
        self.assertEqual(self.robot.safe_zero_calls, [])
        self.assertEqual(len(self.robot.actions), 1)
        hold_action = self.robot.actions[0]
        for joint in JOINTS:
            expected = (
                self.robot.observation[f"{joint}.pos"]
                / self.robot.config.joint_directions[joint]
            )
            self.assertAlmostEqual(hold_action[f"{joint}.pos"], expected)
        self.assertEqual(self.controller.overload_info["torque"], -12.0)

        self.controller._tick(send_action=False)
        self.assertEqual(len(self.robot.actions), 1)
        self.controller._start_teleop()
        self.assertEqual(self.controller.state, "overload")
        self.assertEqual(self.robot.safe_zero_calls, [])

        self.controller._home_after_overload()
        self.assertEqual(len(self.robot.safe_zero_calls), 1)
        self.assertEqual(self.controller.state, "connected")
        self.assertIsNone(self.controller.overload_info)
        self.assertEqual(self.controller.torque_monitor.snapshot(0.0)["filtered"], {})

    def test_positive_overload_limit_also_locks_while_idle(self):
        self.robot.observation["elbow_flex.torque"] = 12.0
        self.controller._tick(send_action=False)
        self.assertEqual(self.controller.state, "overload")
        self.assertFalse(self.controller.teleoping)
        self.assertEqual(len(self.robot.actions), 1)
        self.assertEqual(self.robot.safe_zero_calls, [])

    def test_filtered_overload_locks_even_when_raw_torque_has_fallen(self):
        high_torque = {f"{joint}.torque": 0.0 for joint in JOINTS}
        high_torque["shoulder_lift.torque"] = 20.0
        for index in range(20):
            self.controller.torque_monitor.update(high_torque, float(index))

        self.robot.observation["shoulder_lift.torque"] = 0.0
        self.controller._tick(send_action=False)

        self.assertEqual(self.controller.state, "overload")
        self.assertEqual(self.controller.overload_info["joint"], "shoulder_lift")
        self.assertEqual(self.controller.overload_info["source"], "filtered")
        self.assertGreater(self.controller.overload_info["torque"], 12.0)
        self.assertEqual(len(self.robot.actions), 1)

    def test_torque_limit_is_configurable_and_validated(self):
        base = {"speed": 15.0, "fps": 50.0, "max_relative": 1.0}
        for invalid_limit in (0.9, 20.1, float("nan")):
            with self.subTest(invalid_limit=invalid_limit):
                self.controller._set_params({**base, "torque_limit": invalid_limit})
                self.assertEqual(self.controller.params["torque_limit"], 12.0)

        self.controller._set_params({**base, "torque_limit": 13.0})
        self.robot.observation["shoulder_lift.torque"] = 12.0
        self.controller._tick(send_action=False)
        self.assertEqual(self.controller.state, "connected")

        self.controller._set_params({**base, "torque_limit": 11.5})
        self.controller._tick(send_action=False)
        self.assertEqual(self.controller.state, "overload")
        self.assertEqual(self.controller.overload_info["limit"], 11.5)

    def test_tick_sends_action_only_when_teleoperating(self):
        self.controller._tick(send_action=False)
        self.assertEqual(self.robot.actions, [])
        self.controller._tick(send_action=True)
        self.assertEqual(self.robot.actions, [{"wrist_roll.pos": 2.5}])
        self.controller._last_telemetry = 0.0
        self.controller._tick(send_action=True)
        event = self.events.get_nowait()
        self.assertEqual(event["type"], "telemetry")
        for key in ("observe_ms", "leader_ms", "send_ms", "total_ms"):
            self.assertIn(key, event)
            self.assertGreaterEqual(event[key], 0.0)

    def test_equal_mode_filters_positions_without_console_speed_clamps(self):
        self.controller._set_params(
            {
                "speed": 60,
                "fps": 20,
                "max_relative": 1.0,
                "control_mode": "equal",
                "filter_alpha": 0.5,
            }
        )
        self.assertEqual(self.robot.config.pos_vel_velocity, 150.0)
        self.assertIsNone(self.robot.config.max_relative_target)
        self.assertEqual(self.controller.params["max_relative"], 1.0)

        self.controller._tick(send_action=True)
        self.leader.action = {"wrist_roll.pos": 12.5}
        self.controller._tick(send_action=True)
        self.controller._tick(send_action=True)
        self.assertEqual(
            self.robot.actions,
            [
                {"wrist_roll.pos": 2.5},
                {"wrist_roll.pos": 7.5},
                {"wrist_roll.pos": 10.0},
            ],
        )

        self.controller._set_params(
            {
                "speed": 30,
                "fps": 40,
                "max_relative": 2.0,
                "control_mode": "standard",
                "filter_alpha": 0.5,
            }
        )
        self.assertEqual(self.robot.config.pos_vel_velocity, 30.0)
        self.assertEqual(self.robot.config.max_relative_target, 2.0)

    def test_direct_mode_copies_every_frame_without_filter_or_speed_clamps(self):
        self.controller._set_params(
            {
                "speed": 15,
                "fps": 50,
                "max_relative": 1.0,
                "control_mode": "equal",
                "filter_alpha": 0.5,
            }
        )
        self.controller._tick(send_action=True)
        self.leader.action = {"wrist_roll.pos": 12.5}
        self.controller._tick(send_action=True)
        self.assertEqual(self.robot.actions[-1], {"wrist_roll.pos": 7.5})

        self.controller._set_params(
            {
                "speed": 60,
                "fps": 20,
                "max_relative": 1.0,
                "control_mode": "direct",
                "filter_alpha": 0.05,
            }
        )
        self.assertEqual(self.robot.config.pos_vel_velocity, 150.0)
        self.assertIsNone(self.robot.config.max_relative_target)
        self.assertEqual(self.controller.params["max_relative"], 1.0)

        self.leader.action = {"wrist_roll.pos": 20.0}
        self.controller._tick(send_action=True)
        self.leader.action = {"wrist_roll.pos": -5.0}
        self.controller._tick(send_action=True)
        self.assertEqual(
            self.robot.actions,
            [
                {"wrist_roll.pos": 2.5},
                {"wrist_roll.pos": 7.5},
                {"wrist_roll.pos": 20.0},
                {"wrist_roll.pos": -5.0},
            ],
        )

    def test_drive_speed_applies_only_to_equal_and_direct_modes(self):
        for mode, drive_speed in (("equal", 210.0), ("direct", 180.0)):
            with self.subTest(mode=mode):
                self.controller._set_params(
                    {
                        "speed": 25,
                        "fps": 50,
                        "max_relative": 2.0,
                        "control_mode": mode,
                        "filter_alpha": 0.35,
                        "drive_speed": drive_speed,
                    }
                )
                self.assertEqual(self.controller.params["drive_speed"], drive_speed)
                self.assertEqual(self.robot.config.pos_vel_velocity, drive_speed)
                self.assertIsNone(self.robot.config.max_relative_target)

        standard_params = {
            "speed": 25,
            "fps": 50,
            "max_relative": 2.0,
            "control_mode": "standard",
            "filter_alpha": 0.35,
            "drive_speed": 90.0,
        }
        self.controller._set_params(standard_params)
        self.assertEqual(self.controller.params["drive_speed"], 90.0)
        self.assertEqual(self.robot.config.pos_vel_velocity, 25.0)
        self.assertEqual(self.robot.config.max_relative_target, 2.0)

        for invalid_speed in (29.9, 210.1):
            with self.subTest(invalid_speed=invalid_speed):
                self.controller._set_params(
                    {**standard_params, "drive_speed": invalid_speed}
                )
                self.assertEqual(self.controller.params["drive_speed"], 90.0)
                self.assertEqual(self.robot.config.pos_vel_velocity, 25.0)

    def test_equal_mode_alpha_one_is_exact_copy_and_resets_between_modes(self):
        self.controller._set_params(
            {
                "speed": 15,
                "fps": 50,
                "max_relative": 1.0,
                "control_mode": "equal",
                "filter_alpha": 1.0,
            }
        )
        self.controller._tick(send_action=True)
        self.assertEqual(self.robot.actions, [{"wrist_roll.pos": 2.5}])

        self.controller._set_params(
            {
                "speed": 15,
                "fps": 50,
                "max_relative": 1.0,
                "control_mode": "standard",
                "filter_alpha": 0.5,
            }
        )
        self.controller._set_params(
            {
                "speed": 15,
                "fps": 50,
                "max_relative": 1.0,
                "control_mode": "equal",
                "filter_alpha": 0.5,
            }
        )
        self.leader.action = {"wrist_roll.pos": 20.0}
        self.controller._tick(send_action=True)
        self.assertEqual(self.robot.actions[-1], {"wrist_roll.pos": 20.0})

    def test_equal_mode_cannot_be_enabled_while_teleoperating(self):
        self.controller.teleoping = True
        self.controller.state = "teleop"
        self.controller._set_params(
            {
                "speed": 15,
                "fps": 50,
                "max_relative": 1.0,
                "control_mode": "equal",
                "filter_alpha": 0.5,
            }
        )
        self.assertEqual(self.controller.params["control_mode"], "standard")
        self.assertEqual(self.robot.config.pos_vel_velocity, 15.0)
        self.assertEqual(self.robot.config.max_relative_target, 1.0)

    def test_equal_mode_homing_restores_unclamped_direct_configuration(self):
        self.controller._set_params(
            {
                "speed": 45,
                "fps": 50,
                "max_relative": 2.0,
                "control_mode": "equal",
                "filter_alpha": 0.5,
            }
        )
        self.controller.teleoping = True
        self.controller.state = "teleop"
        self.controller._stop_teleop()
        self.assertEqual(self.robot.safe_zero_calls[0]["speed"], 15.0)
        self.assertEqual(self.robot.config.pos_vel_velocity, 150.0)
        self.assertIsNone(self.robot.config.max_relative_target)

    def test_relative_limit_tracks_requested_speed(self):
        self.controller._set_params({"speed": 60, "fps": 20, "max_relative": 1.0})
        self.assertEqual(self.controller.params["max_relative"], 3.0)
        self.assertEqual(self.robot.config.max_relative_target, 3.0)
        warning = self.events.get_nowait()
        self.assertEqual(warning["type"], "log")
        self.assertIn("已联动", warning["message"])
        event = self.events.get_nowait()
        self.assertEqual(event["type"], "params")
        self.assertEqual(event["max_relative"], 3.0)
        self.controller._set_params({"speed": 30, "fps": 40, "max_relative": 2.0})
        self.assertEqual(self.controller.params["max_relative"], 2.0)

    def test_live_parameters_are_applied_and_validated(self):
        self.controller._set_params({"speed": 30, "fps": 40, "max_relative": 2.0})
        self.assertEqual(self.robot.config.pos_vel_velocity, 30.0)
        self.assertEqual(self.robot.config.max_relative_target, 2.0)
        self.assertEqual(self.controller.params["fps"], 40.0)

        self.controller._set_params({"speed": 500, "fps": 20, "max_relative": 1.0})
        self.assertEqual(self.robot.config.pos_vel_velocity, 30.0)
        self.assertEqual(self.controller.params["speed"], 30.0)

    def test_stop_homes_with_cap_and_restores_user_parameters(self):
        self.controller._set_params({"speed": 45, "fps": 30, "max_relative": 2.0})
        self.controller.teleoping = True
        self.controller.state = "teleop"
        self.controller._stop_teleop()

        self.assertFalse(self.controller.teleoping)
        self.assertEqual(self.controller.state, "connected")
        self.assertEqual(len(self.robot.safe_zero_calls), 1)
        self.assertEqual(self.robot.safe_zero_calls[0]["speed"], 15.0)
        self.assertIsNone(self.robot.safe_zero_calls[0]["max_relative"])
        self.assertEqual(self.robot.config.pos_vel_velocity, 45.0)
        self.assertEqual(self.robot.config.max_relative_target, 2.0)

    def test_normal_disconnect_homes_exactly_once(self):
        self.controller._disconnect_pair()
        self.assertEqual(len(self.robot.safe_zero_calls), 1)
        self.assertEqual(self.robot.disconnect_calls, 1)
        self.assertEqual(self.leader.disconnect_calls, 1)
        self.assertEqual(self.controller.state, "disconnected")

    def test_emergency_disables_without_homing(self):
        self.controller.teleoping = True
        self.controller.state = "teleop"
        self.controller._emergency()
        self.assertEqual(self.robot.disable_calls, 1)
        self.assertEqual(len(self.robot.safe_zero_calls), 0)
        self.assertEqual(self.robot.disconnect_calls, 1)
        assert not self.robot.is_connected
        self.assertEqual(self.controller.state, "disconnected")

    def test_disconnect_still_closes_device_if_homing_fails(self):
        attempts = []
        def fail_home(exit_on_complete=False):
            attempts.append(self.robot.config.pos_vel_velocity)
            raise RuntimeError("simulated feedback failure")

        self.controller.params["control_mode"] = "direct"
        self.controller._restore_drive_config()
        self.robot.safe_zero = fail_home
        self.controller._disconnect_pair()
        self.assertEqual(attempts, [15.0])
        self.assertEqual(self.robot.disconnect_calls, 1)
        assert not self.robot.is_connected

    def test_calibration_cancel_does_not_home_or_save(self):
        device = FakeCalibrationFollower()
        controller = ArmController(
            self.events,
            calibration_factory=lambda kind, ports, params: device,
        )
        controller._start_calibration("follower", controller.ports)
        self.assertEqual(controller.state, "calibrating")
        self.assertFalse(device.connect_calibrate_arg)
        self.assertTrue(device._skip_safe_zero_on_disconnect)
        self.assertEqual(device.bus.disable_calls, 1)

        controller._cancel_calibration()
        self.assertEqual(controller.state, "disconnected")
        self.assertEqual(device.disconnect_calls, 1)
        self.assertEqual(len(device.safe_zero_calls), 0)
        self.assertFalse(device.saved)

    def test_follower_calibration_apply_sets_all_motors_and_saves(self):
        self._require_lerobot()
        device = FakeCalibrationFollower()
        controller = ArmController(
            self.events,
            calibration_factory=lambda kind, ports, params: device,
        )
        controller._start_calibration("follower", controller.ports)
        controller._apply_calibration()

        self.assertTrue(device.saved)
        self.assertEqual(len(device.calibration), 7)
        self.assertEqual([motor.zero_calls for motor in device.motors.values()], [1] * 7)
        self.assertEqual(device.disconnect_calls, 1)
        self.assertEqual(len(device.safe_zero_calls), 0)
        self.assertEqual(controller.state, "disconnected")

    def test_leader_calibration_apply_sets_all_origins_and_saves(self):
        self._require_lerobot()
        device = FakeCalibrationLeader()
        controller = ArmController(
            self.events,
            calibration_factory=lambda kind, ports, params: device,
        )
        controller._start_calibration("leader", controller.ports)
        controller._apply_calibration()

        self.assertTrue(device.saved)
        self.assertEqual(len(device.calibration), 7)
        self.assertEqual(device.bus.unlocked, list(range(7)))
        self.assertEqual(device.bus.origins, list(range(7)))
        self.assertEqual(device.disconnect_calls, 1)
        self.assertEqual(controller.state, "disconnected")


if __name__ == "__main__":
    unittest.main()

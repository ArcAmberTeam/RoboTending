import queue
import time
import unittest
from unittest.mock import patch

import numpy as np

from controller import ArmController, PoseSyncUnavailable
from tag_center_ik import TagCenterIK
from test_controller import FakeLeader, FakeRobot
from visual_servo import SERVO_JOINTS, ServoConfig, ServoStep, TagMeasurement


def observation():
    return dict(zip(
        (f"{joint}.pos" for joint in SERVO_JOINTS),
        (15.0, -30.0, -45.0, 20.0, 12.0, -25.0),
    ))


def detection(x=320, y=240):
    return {
        "id": 0, "family": "25h9", "center": (x, y), "size_px": 40,
        "image_width": 640, "image_height": 480, "timestamp": time.monotonic(),
        "corners": [(x - 20, y - 20), (x + 20, y - 20), (x + 20, y + 20), (x - 20, y + 20)],
    }


class TagCenterIKTests(unittest.TestCase):
    def test_delayed_frames_converge_with_independent_axis_signs(self):
        config = ServoConfig(
            servo_mode="center_ik", speed_deg_s=20, step_deg=20 / 30,
            center_tolerance=0.02, max_travel_deg=12,
            horizontal_sign=-1, vertical_sign=1,
        )
        solver = TagCenterIK("both")
        pose = observation()
        solver.reset(pose)
        reference = np.array([pose["wrist_yaw.pos"], pose["wrist_flex.pos"]])
        directions = {"wrist_yaw": -1, "wrist_flex": 1}
        # Signed image response with small cross-coupling between the axes.
        response = np.array(((1.0, 0.12), (0.10, -1.0)))
        initial_bearing = np.degrees(np.arctan(np.array((-53.0, 64.0)) / 520))

        def error(feedback):
            angles = np.array([feedback["wrist_yaw.pos"], feedback["wrist_flex.pos"]])
            return 520 * np.tan(np.radians(initial_bearing + response @ (angles - reference)))

        history = [pose.copy()] * 3
        moved_joints = set()
        for _ in range(100):
            sample = history[-3]
            x, y = np.array((320, 240)) + error(sample)
            tag = TagMeasurement.from_dict(detection(x, y))
            step = solver.compute_step(config, tag, pose, directions, sample)
            self.assertIn(step.phase, ("align", "holding"))
            self.assertLessEqual(len(step.deltas), 1)
            for joint, action_delta in step.deltas.items():
                pose[f"{joint}.pos"] += action_delta * directions[joint]
                moved_joints.add(joint)
            history.append(pose.copy())
        self.assertEqual(moved_joints, {"wrist_yaw", "wrist_flex"})
        self.assertLessEqual(abs(error(pose)[0]), 6.4)
        self.assertLessEqual(abs(error(pose)[1]), 4.8)

    def test_axis_selection_sign_inversion_and_joint_swap_are_independent(self):
        pose = observation()
        tag = TagMeasurement.from_dict(detection(x=400, y=320))
        for axis, mapping_key, other_key, joint in (
            ("horizontal", "horizontal_sign", "vertical_sign", "wrist_flex"),
            ("vertical", "vertical_sign", "horizontal_sign", "wrist_yaw"),
        ):
            solver = TagCenterIK(axis)
            solver.reset(pose)

            def correction(sign, other_sign):
                config = ServoConfig.from_dict({
                    "servo_mode": "center_ik", "horizontal_joint": "wrist_flex",
                    "vertical_joint": "wrist_yaw", mapping_key: sign, other_key: other_sign,
                })
                return solver.compute_step(config, tag, pose, {joint: -1}, pose).deltas

            positive = correction(1, 1)
            self.assertEqual(set(positive), {joint})
            self.assertLess(positive[joint], 0)  # Negative action is a positive motor angle.
            self.assertEqual(correction(1, -1), positive)
            self.assertEqual(correction(-1, 1), {joint: -positive[joint]})

    def test_both_mode_alternates_only_when_both_axes_need_adjustment(self):
        pose = observation()
        tag = TagMeasurement.from_dict(detection(x=400, y=335))
        config = ServoConfig(servo_mode="center_ik")
        solver = TagCenterIK("both")
        solver.reset(pose)
        first = solver.compute_step(config, tag, pose, {}, pose)
        second = solver.compute_step(config, tag, pose, {}, pose)
        self.assertEqual(len(first.deltas), 1)
        self.assertEqual(len(second.deltas), 1)
        self.assertEqual(set(first.deltas) | set(second.deltas), {"wrist_yaw", "wrist_flex"})

    def start_tracking(self, **options):
        controller = ArmController(queue.Queue())
        robot = FakeRobot()
        robot.config.joint_limits = {joint: (-180, 180) for joint in SERVO_JOINTS}
        robot.observation.update(observation())
        controller.robot, controller.leader, controller.state = robot, FakeLeader(), "connected"
        controller._remember_pose(robot.observation)
        request = {
            "confirmed": True, "center_axes": "both", "tag_id": 0, "family": "25h9",
            "horizontal_joint": "wrist_yaw", "horizontal_sign": -1,
            "vertical_joint": "wrist_flex", "vertical_sign": -1, **options,
        }
        controller._handle_command("center_start", request)
        self.assertTrue(controller.auto_tracking)
        self.assertEqual(robot.actions, [])
        return controller, robot

    def test_controller_holds_on_loss_and_resumes_only_for_a_fresh_matching_tag(self):
        controller, robot = self.start_tracking()
        controller._tick(True)
        self.assertEqual(robot.actions, [])
        self.assertIsNotNone(controller.auto_wait_started_at)
        controller._set_vision_target(detection())
        controller._tick(True)
        self.assertEqual(robot.actions[-1], controller._observation_to_action(robot.observation))
        controller._set_vision_target(detection(x=390))
        controller._tick(True)
        self.assertNotEqual(robot.actions[-1], robot.actions[-2])
        self.assertEqual(robot.actions[-1]["gripper.pos"], robot.actions[-2]["gripper.pos"])
        action_count = len(robot.actions)
        controller._tick(True)
        self.assertEqual(len(robot.actions), action_count)
        controller._set_vision_target(None)
        controller._tick(True)
        self.assertTrue(controller.auto_tracking)
        self.assertIsNotNone(controller.auto_wait_started_at)
        self.assertEqual(robot.actions[-1], controller._observation_to_action(robot.observation))

        for target in (None, {**detection(x=390), "family": "36h11"},
                       {**detection(x=390), "timestamp": time.monotonic() - 1}):
            controller._set_vision_target(target)
            controller._tick(True)
            self.assertEqual(len(robot.actions), action_count + 1)

        origin = controller.auto_origin.copy()
        # Both waiting and actively tracking are allowed past the old deadline.
        controller.auto_started_at -= 200
        controller.auto_wait_started_at -= 200
        controller._set_vision_target(detection(x=390))
        controller._tick(True)
        self.assertTrue(controller.auto_tracking)
        self.assertIsNone(controller.auto_wait_started_at)
        self.assertEqual(controller.auto_origin, origin)
        self.assertNotEqual(robot.actions[-1], robot.actions[-2])
        self.assertEqual(len(robot.actions), action_count + 2)
        controller._set_vision_target(detection(x=390))
        controller._tick(True)
        self.assertTrue(controller.auto_tracking)
        self.assertEqual(len(robot.actions), action_count + 3)
        self.assertEqual(robot.safe_zero_calls, [])

    def test_feedback_gap_and_unreachable_step_keep_tracking_enabled(self):
        controller, robot = self.start_tracking()
        controller._set_vision_target(detection(x=390))
        controller._tick(True)
        action_count = len(robot.actions)
        controller._set_vision_target(detection(x=390))
        with patch.object(controller, "_pose_at", side_effect=PoseSyncUnavailable("反馈有间隔")):
            controller._tick(True)
        self.assertTrue(controller.auto_tracking)
        self.assertEqual(controller.auto_wait_phase, "waiting_feedback")
        self.assertEqual(len(robot.actions), action_count + 1)
        self.assertEqual(robot.actions[-1], controller._observation_to_action(robot.observation))

        controller._set_vision_target(detection(x=390))
        with patch.object(controller._tag_center_ik, "compute_step",
                          return_value=ServoStep("waiting_range", {}, None, 0.2, 0.0, "行程受限")):
            controller._tick(True)
        self.assertEqual(controller.auto_wait_phase, "waiting_range")
        self.assertTrue(controller.auto_tracking)
        self.assertEqual(len(robot.actions), action_count + 1)

        controller._set_vision_target(detection(x=390))
        controller._tick(True)
        self.assertIsNone(controller.auto_wait_phase)
        self.assertTrue(controller.auto_tracking)
        self.assertEqual(len(robot.actions), action_count + 2)

    def test_speed_change_updates_driver_and_proposed_step_while_tracking(self):
        controller, robot = self.start_tracking(speed_deg_s=2)
        self.assertEqual(robot.config.pos_vel_velocity, 2)
        hold = controller._observation_to_action(robot.observation)
        controller._set_vision_target(detection(x=390))
        controller._tick(True)
        slow = max(abs(value - hold[key]) for key, value in robot.actions[-1].items())
        controller._handle_command("center_speed", {"speed_deg_s": 20})
        self.assertEqual(robot.config.pos_vel_velocity, 20)
        controller._handle_command("center_speed", {"speed_deg_s": 21})
        self.assertEqual(robot.config.pos_vel_velocity, 20)
        controller._set_vision_target(detection(x=390))
        controller._tick(True)
        fast = max(abs(value - hold[key]) for key, value in robot.actions[-1].items())
        self.assertGreater(fast, slow)
        self.assertLessEqual(fast, 20 / 30 + 1e-8)

    def test_limit_rounding_clamps_to_the_boundary_but_real_overrun_stops(self):
        controller, robot = self.start_tracking()
        key = "elbow_flex.pos"
        # Use the elbow's real upper bound and a feedback value just below it.
        robot.config.joint_limits["elbow_flex"] = (-180, 0)
        controller.auto_origin[key] = -2.0
        robot.observation[key] = -0.05
        controller._set_vision_target(detection(x=390))
        rounding_step = ServoStep("align", {"elbow_flex": 0.05 + 1e-8}, None, 0.2, 0.0, "")
        with patch.object(controller, "_compute_auto_step", return_value=rounding_step):
            controller._tick(True)
        self.assertTrue(controller.auto_tracking)
        self.assertEqual(robot.actions[-1][key], 0.0)

        controller._set_vision_target(detection(x=390))
        outside_step = ServoStep("align", {"elbow_flex": 0.06}, None, 0.2, 0.0, "")
        with patch.object(controller, "_compute_auto_step", return_value=outside_step):
            controller._tick(True)
        self.assertFalse(controller.auto_tracking)
        self.assertAlmostEqual(robot.actions[-1][key], -0.05)

    def test_manual_stop_while_waiting_disarms_auto_resume(self):
        controller, robot = self.start_tracking()
        controller._set_vision_target(None)
        controller._tick(True)
        controller._handle_command("auto_stop", {})
        self.assertFalse(controller.auto_tracking)
        self.assertIsNone(controller.auto_wait_started_at)
        action_count = len(robot.actions)
        controller._set_vision_target(detection(x=390))
        controller._tick(False)
        self.assertEqual(len(robot.actions), action_count)

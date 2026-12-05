import math
import unittest
from dataclasses import replace
from unittest.mock import patch

import cv2
import numpy as np

from camera_calibration import CameraCalibration
from point_follow import WholeArmPointFollower
from robot_model import RobotModel, compose_transform
from test_whole_arm_kinematics import HARDWARE_LIMITS
from test_whole_arm_servo import projected_measurement
from visual_servo import SERVO_JOINTS, ServoConfig


class PointFollowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()

    def setUp(self):
        self.config = ServoConfig.from_dict({'servo_mode': 'whole_arm', 'max_travel_deg': 90.})
        self.observation = {joint + '.pos': value for joint, value in zip(SERVO_JOINTS, (0., -60., -60., 0., 0., 0.))}
        self.observation['gripper.pos'] = 0.
        self.origin = dict(self.observation)
        self.servo = WholeArmPointFollower(self.model)
        self.servo.reset(self.observation, HARDWARE_LIMITS)
        self.directions = dict.fromkeys(SERVO_JOINTS, 1.)
        self.sequence = 0

    def camera(self):
        return self.servo.ik.camera(np.radians([self.observation[j + '.pos'] for j in SERVO_JOINTS]))[1]

    def tag(self, relative_position):
        target = self.camera().copy()
        target[:3, 3] = (self.camera() @ np.r_[relative_position, 1.])[:3]
        return target

    def measurement(self, target):
        relative = np.linalg.inv(self.camera()) @ target
        rvec, _ = cv2.Rodrigues(relative[:3, :3])
        self.sequence += 1
        return replace(projected_measurement(relative[:3, 3], rvec=rvec), timestamp=float(self.sequence))

    def run_to_hold(self, target, max_steps=800):
        for _ in range(max_steps):
            step = self.servo.compute_step(self.config, self.measurement(target), self.observation, self.directions)
            if step.phase == 'holding':
                return step
            self.assertIn(step.phase, ('whole_arm', 'align'), step.message)
            for joint, delta in step.deltas.items():
                self.assertLessEqual(abs(delta), min(self.config.step_deg, self.config.speed_deg_s / 30.) + 1e-8)
                self.observation[joint + '.pos'] += delta * self.directions[joint]
                lower, upper = self.servo.joint_limits[joint]
                self.assertTrue(lower - 1e-8 <= self.observation[joint + '.pos'] <= upper + 1e-8)
                self.assertLessEqual(abs(self.observation[joint + '.pos'] - self.origin[joint + '.pos']), self.config.max_travel_deg + 1e-8)
        self.fail('Did not reach holding: ' + step.message)

    def test_far_target_converges_with_bounded_six_joint_commands(self):
        target = self.tag((.03, .02, .4))
        step = self.run_to_hold(target)
        self.assertAlmostEqual(step.distance_mm, 250., delta=20.)
        camera = self.camera()
        ray = target[:3, 3] - camera[:3, 3]
        aim = self.servo._axis_angle_degrees(camera[:3, 2], ray / np.linalg.norm(ray))
        self.assertLess(aim, 2.)

    def test_lateral_vertical_and_depth_changes_resume_and_reach_hold(self):
        # Offsets are expressed in the starting camera frame, then fixed in base.
        initial_camera = self.camera()
        target = self.tag((0., 0., .25))
        self.run_to_hold(target)
        for axis in range(3):
            for sign in (-1., 1.):
                with self.subTest(axis=axis, sign=sign):
                    moved = target.copy()
                    moved[:3, 3] += initial_camera[:3, axis] * sign * .045
                    self.run_to_hold(moved)
                    goal = moved[:3, 3] - self.servo.approach_axis * .25
                    self.assertLessEqual(np.linalg.norm(goal - self.camera()[:3, 3]), .0201)
                    self.run_to_hold(target)

    def test_tag_roll_does_not_command_tool_roll(self):
        target = self.tag((.03, .02, .4))
        first = self.servo.compute_step(self.config, self.measurement(target), self.observation, self.directions)
        target[:3, :3] = target[:3, :3] @ compose_transform(rpy=(0., 0., math.pi / 4))[:3, :3]
        second = self.servo.compute_step(self.config, self.measurement(target), self.observation, self.directions)
        self.assertEqual(first.phase, second.phase)
        np.testing.assert_allclose([first.deltas.get(j, 0.) for j in SERVO_JOINTS],
                                   [second.deltas.get(j, 0.) for j in SERVO_JOINTS], atol=1e-8)

    def test_target_height_is_followed_in_robot_base_coordinates(self):
        target = self.tag((0., 0., .25))
        self.run_to_hold(target)
        before = self.camera()[:3, 3].copy()
        target[2, 3] += .04
        self.run_to_hold(target)
        self.assertGreater(self.camera()[2, 3] - before[2], .02)

    def test_repeated_image_does_not_move_world_target_with_robot(self):
        measurement = self.measurement(self.tag((.03, .02, .4)))
        self.servo.compute_step(self.config, measurement, self.observation, self.directions)
        target = self.servo.tag_base.copy()
        self.observation['shoulder_pan.pos'] += .1
        self.servo.compute_step(self.config, measurement, self.observation, self.directions)
        np.testing.assert_array_equal(self.servo.tag_base, target)

    def test_image_uses_sampled_pose_instead_of_current_pose(self):
        measurement = self.measurement(self.tag((.03, .02, .4)))
        original_camera = self.camera().copy()
        self.observation['shoulder_pan.pos'] += 1.
        self.servo.set_measurement_pose(self.origin)
        self.servo.compute_step(self.config, measurement, self.observation, self.directions)
        expected = (original_camera @ np.array((.03, .02, .4, 1.)))[:3]
        np.testing.assert_allclose(self.servo.tag_base[:3, 3], expected, atol=1e-8)

    def test_standoff_can_retreat_but_emergency_proximity_stops(self):
        target = self.tag((0., 0., .20))
        step = self.servo.compute_step(self.config, self.measurement(target), self.observation, self.directions)
        self.assertEqual(step.phase, 'whole_arm', step.message)
        for joint, delta in step.deltas.items():
            self.observation[joint + '.pos'] += delta
        self.assertGreater(np.linalg.norm(target[:3, 3] - self.camera()[:3, 3]), .20)
        close = self.servo.compute_step(self.config, self.measurement(self.tag((0., 0., .10))), self.observation, self.directions)
        self.assertEqual(close.phase, 'too_close')
        self.assertEqual(close.deltas, {})

    def test_hold_hysteresis_rejects_small_target_jitter(self):
        target = self.tag((0., 0., .25))
        self.run_to_hold(target)
        for offset in (.019, .025, -.025, 0.):
            moved = target.copy()
            moved[:3, 3] += self.servo.approach_axis * offset
            step = self.servo.compute_step(self.config, self.measurement(moved), self.observation, self.directions)
            self.assertEqual(step.phase, 'holding')
            self.assertEqual(step.deltas, {})

    def test_no_endpoint_search_and_failure_emits_no_motion(self):
        with patch.object(self.servo.ik, 'solve', side_effect=AssertionError('No endpoint IK in fast loop')):
            self.run_to_hold(self.tag((.03, .02, .4)))
        target = self.tag((.03, .02, .4))
        with patch.object(self.servo.ik, 'bounded_dls', return_value=np.zeros(6)):
            step = self.servo.compute_step(self.config, self.measurement(target), self.observation, self.directions)
        self.assertEqual(step.phase, 'unreliable')
        self.assertEqual(step.deltas, {})

    def test_validated_nonidentity_camera_mount_is_used(self):
        matrix = np.array(((520., 0., 320.), (0., 520., 240.), (0., 0., 1.)))
        calibration = CameraCalibration(matrix, np.zeros(5), compose_transform(xyz=(.025, -.01, .02), rpy=(.1, -.2, .15)), validated=True)
        self.servo = WholeArmPointFollower(self.model, calibration)
        self.servo.reset(self.observation, HARDWARE_LIMITS)
        self.run_to_hold(self.tag((.02, -.02, .35)))

    def test_edge_target_can_recover_visibility_without_approaching_blindly(self):
        target = self.tag((.15, 0., .30))
        measurement = self.measurement(target)
        step = self.servo.compute_step(self.config, measurement, self.observation, self.directions)
        self.assertEqual(step.phase, 'align', step.message)
        initial_margin = self.servo._visible(self.config, measurement, self.camera(), 0.)
        self.assertLess(initial_margin, self.servo.IMAGE_MARGIN_PX)
        for joint, delta in step.deltas.items():
            self.observation[joint + '.pos'] += delta
        self.assertGreater(self.servo._visible(self.config, measurement, self.camera(), 0.), initial_margin)

    def test_exhausted_travel_never_generates_motion_outside_bounds(self):
        self.servo.reset(self.observation, {j: (v, v) for j, v in zip(SERVO_JOINTS, (0., -60., -60., 0., 0., 0.))})
        step = self.servo.compute_step(self.config, self.measurement(self.tag((.03, .02, .4))), self.observation, self.directions)
        self.assertEqual(step.phase, 'unreliable')
        self.assertEqual(step.deltas, {})

    def test_reversed_or_invalid_input_does_not_issue_motion(self):
        measurement = self.measurement(self.tag((.03, .02, .4)))
        self.servo.compute_step(self.config, measurement, self.observation, self.directions)
        reversed_frame = replace(measurement, timestamp=measurement.timestamp - 1)
        result = self.servo.compute_step(self.config, reversed_frame, self.observation, self.directions)
        self.assertEqual(result.phase, 'unreliable')
        self.assertEqual(result.deltas, {})
        for bad in (replace(measurement, corners=None), replace(measurement, size_px=5.)):
            result = self.servo.compute_step(self.config, bad, self.observation, self.directions)
            self.assertEqual(result.phase, 'unreliable')
            self.assertEqual(result.deltas, {})

    def test_action_direction_scaling_preserves_the_same_motor_step(self):
        target = self.tag((.03, .02, .4))
        measurement = self.measurement(target)
        positive = self.servo.compute_step(self.config, measurement, self.observation, self.directions)
        directions = dict(self.directions, shoulder_pan=-1., wrist_roll=-2.)
        negative = self.servo.compute_step(self.config, measurement, self.observation, directions)
        for joint in SERVO_JOINTS:
            self.assertAlmostEqual(positive.deltas.get(joint, 0.), negative.deltas.get(joint, 0.) * directions[joint])


if __name__ == '__main__':
    unittest.main()

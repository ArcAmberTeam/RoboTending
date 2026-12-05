import unittest

import numpy as np

from tag_whole_arm_ik import TagWholeArmIK
from test_tag_approach_ik import ranged_tag
from test_tag_center_ik import observation
from visual_servo import SERVO_JOINTS, ServoConfig


class TagWholeArmIKTests(unittest.TestCase):
    def setUp(self):
        self.config = ServoConfig(
            servo_mode="center_ik", speed_deg_s=3, step_deg=0.1,
            target_distance_mm=250, distance_tolerance_mm=12, center_tolerance=0.02,
            max_travel_deg=12,
        )
        self.directions = dict(zip(SERVO_JOINTS, (-1, -1, 1, 1, 1, -1)))
        self.pose = observation()
        self.solver = TagWholeArmIK(self.config)
        self.solver.reset(self.pose)

    def compute(self, distance=510, x=320, y=240):
        return self.solver.compute_step(
            self.config, ranged_tag(distance, x, y), self.pose, self.directions, self.pose,
        )

    def test_six_joint_solver_corrects_image_and_range_in_the_same_step(self):
        for _ in range(2):
            self.assertEqual(self.compute(x=354, y=225).deltas, {})
        action = self.compute(x=354, y=225)
        self.assertIn(action.phase, {"align", "whole_arm"})
        self.assertTrue(set(action.deltas) & {"shoulder_pan", "shoulder_lift", "elbow_flex"})
        self.assertTrue(set(action.deltas) & {"wrist_flex", "wrist_yaw", "wrist_roll"})
        self.assertLessEqual(max(abs(value) for value in action.deltas.values()), 0.100001)
        self.assertLessEqual(np.linalg.norm(action.motion_vector_mm), 2.000001)

    def test_verified_mapping_solves_from_the_previously_stalled_live_pose(self):
        self.pose.update({
            f"{joint}.pos": value for joint, value in zip(
                SERVO_JOINTS, (-0.27, -0.01, -1.52, 10.26, -13.06, -1.48),
            )
        })
        self.solver.reset(self.pose)
        mount = self.solver.ik.camera_extrinsic[:3, :3]
        self.assertAlmostEqual(np.linalg.det(mount), 1.0)
        self.assertEqual(mount[2, 2], -1.0)
        for _ in range(3):
            step = self.compute(distance=722, x=314.5, y=244.5)
        self.assertTrue(step.deltas, step.message)
        self.assertGreater(step.motion_vector_mm[2], 0.0)

    def test_visual_progress_gate_stops_if_the_camera_view_does_not_change(self):
        for _ in range(3):
            self.compute()
        self.pose["shoulder_pan.pos"] += 4.0
        step = self.compute()
        self.assertEqual(step.phase, "approach_blocked")
        self.assertEqual(step.deltas, {})
        self.assertIsNone(step.motion_vector_mm)

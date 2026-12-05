import unittest

import numpy as np

from tag_approach_ik import TagApproachIK
from test_tag_center_ik import detection, observation
from visual_servo import SERVO_JOINTS, ServoConfig, TagMeasurement


def ranged_tag(distance, x=320, y=240, width_mm=50, focal=520):
    side = width_mm * focal / distance
    half = side / 2
    return TagMeasurement.from_dict({
        **detection(x, y), "size_px": side,
        "corners": (
            (x - half, y - half), (x + half, y - half),
            (x + half, y + half), (x - half, y + half),
        ),
    })


class TagApproachIKTests(unittest.TestCase):
    def setUp(self):
        self.config = ServoConfig(
            servo_mode="center_ik", speed_deg_s=5, step_deg=5 / 30,
            target_distance_mm=250, distance_tolerance_mm=12, center_tolerance=0.02,
            max_travel_deg=12,
        )
        self.pose = observation()
        self.solver = TagApproachIK()
        self.solver.reset(self.pose)
        self.directions = dict(zip(SERVO_JOINTS, (-1, -1, 1, 1, 1, -1)))

    def compute(self, measurement):
        return self.solver.compute_step(
            self.config, measurement, self.pose, self.directions, self.pose,
        )

    def apply_step(self, step):
        for joint, delta in step.deltas.items():
            self.pose[f"{joint}.pos"] += delta * self.directions[joint]

    def tool(self):
        return self.solver.ik.camera(
            np.radians([self.pose[f"{joint}.pos"] for joint in SERVO_JOINTS])
        )[1]

    def test_centers_first_then_approaches_along_tool_forward_within_step_limit(self):
        correction = self.compute(ranged_tag(410, x=386))
        self.assertEqual(correction.phase, "align")
        self.assertEqual(correction.motion_direction, "right")
        self.assertEqual(set(correction.deltas), {"wrist_yaw"})
        for _ in range(2):
            collecting = self.compute(ranged_tag(410))
            self.assertEqual(collecting.phase, "holding")
            self.assertEqual(collecting.deltas, {})
        step = self.compute(ranged_tag(410))
        self.assertEqual(step.phase, "approach")
        self.assertEqual(step.motion_direction, "forward")
        self.assertAlmostEqual(step.distance_mm, 410, places=1)
        before = self.tool()
        self.apply_step(step)
        after = self.tool()
        displacement_mm = (after[:3, 3] - before[:3, 3]) * 1000
        self.assertGreater(displacement_mm @ before[:3, 2], 0.04)
        self.assertAlmostEqual(step.motion_amount, displacement_mm @ before[:3, 2])
        self.assertLessEqual(np.linalg.norm(displacement_mm), 2.000001)

    def test_known_size_controls_range_and_arrival_never_retreats(self):
        same_image = ranged_tag(500, width_mm=100, x=321)
        arrived = self.compute(same_image)
        self.assertAlmostEqual(arrived.distance_mm, 250, delta=0.1)
        for depth in (251, 210):
            step = self.compute(ranged_tag(depth))
            self.assertEqual(step.phase, "holding")
            self.assertEqual(step.deltas, {})
        too_close = self.compute(ranged_tag(130, x=350))
        self.assertEqual(too_close.phase, "too_close")
        self.assertEqual(too_close.deltas, {})

    def test_distance_not_shrinking_caps_unverified_travel(self):
        origin = self.tool()[:3, 3].copy()
        phases = []
        for _ in range(80):
            step = self.compute(ranged_tag(400))
            phases.append(step.phase)
            if step.phase == "approach_blocked":
                break
            self.apply_step(step)
        self.assertIn("approach", phases)
        self.assertEqual(step.phase, "approach_blocked")
        self.assertEqual(step.deltas, {})
        self.assertLessEqual(np.linalg.norm(self.tool()[:3, 3] - origin) * 1000, 10.001)

    def test_estimated_range_feedback_converges_to_the_standoff(self):
        initial_tool = self.tool()
        target = initial_tool[:3, 3] + 0.310 * initial_tool[:3, 2]
        for _ in range(120):
            distance = np.linalg.norm(target - self.tool()[:3, 3]) * 1000
            step = self.compute(ranged_tag(distance))
            self.assertIn(step.phase, {"approach", "holding"})
            if step.phase == "holding" and distance <= 262:
                break
            self.apply_step(step)
        self.assertEqual(step.phase, "holding")
        self.assertGreaterEqual(distance, 250)
        self.assertLessEqual(distance, 262)
        self.assertEqual(step.deltas, {})

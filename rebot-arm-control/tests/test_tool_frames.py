import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

from robot_model import GRASP_ALIGNMENT, RobotModel, compose_transform
from tool_frames import (
    grasp_delta_from_values,
    load_grasp_delta,
    save_grasp_delta,
    validate_grasp_values,
)


class ToolFrameTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()

    def test_geometric_center_is_finite_and_symmetric_in_opening_axis(self):
        center = self.model.gripper_geometry_center()
        self.assertEqual(center.shape, (3,))
        self.assertTrue(np.isfinite(center).all())
        self.assertLess(center[0], 0.0)
        self.assertAlmostEqual(center[1], 0.0, places=6)

    def test_end_and_gripper_frames_follow_fk_without_changing_orientation(self):
        fk = self.model.forward_kinematics({"joint1": 0.4, "joint2": -0.5})
        frames = self.model.tool_frames(fk)
        np.testing.assert_allclose(frames["end"], fk["end_link"])
        np.testing.assert_allclose(frames["gripper"][:3, :3], fk["end_link"][:3, :3])
        expected = fk["end_link"] @ compose_transform(xyz=self.model.gripper_geometry_center())
        np.testing.assert_allclose(frames["gripper"], expected)

    def test_grasp_axes_are_right_handed_with_z_approach_and_y_closing(self):
        frames = self.model.tool_frames(self.model.forward_kinematics({}))
        rotation = frames["grasp"][:3, :3]
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-8)
        self.assertAlmostEqual(np.linalg.det(rotation), 1.0)
        end_rotation = frames["end"][:3, :3]
        np.testing.assert_allclose(rotation[:, 2], -end_rotation[:, 0], atol=1e-8)
        np.testing.assert_allclose(rotation[:, 1], end_rotation[:, 1], atol=1e-8)
        np.testing.assert_allclose(rotation[:, 0], end_rotation[:, 2], atol=1e-8)

    def test_translation_delta_is_expressed_in_aligned_grasp_axes(self):
        base = self.model.tool_frames(self.model.forward_kinematics({}))
        moved = self.model.tool_frames(
            self.model.forward_kinematics({}), grasp_delta_from_values((0, 20, 30), (0, 0, 0))
        )
        expected = base["grasp"][:3, 3] + base["grasp"][:3, 1] * 0.020 + base["grasp"][:3, 2] * 0.030
        np.testing.assert_allclose(moved["grasp"][:3, 3], expected, atol=1e-8)

    def test_configuration_round_trip_and_validation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "frames.json"
            save_grasp_delta(path, (10, -20, 30), (5, -10, 15))
            delta, xyz, rpy = load_grasp_delta(path)
            self.assertEqual(xyz, (10, -20, 30))
            self.assertEqual(rpy, (5, -10, 15))
            np.testing.assert_allclose(delta[:3, 3], (0.01, -0.02, 0.03))
            data = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(data["reference"], "official_finger_geometry_center")
        with self.assertRaises(ValueError):
            validate_grasp_values((0, 0, 501), (0, 0, 0))
        with self.assertRaises(ValueError):
            validate_grasp_values((0, 0, 0), (181, 0, 0))
        with self.assertRaises(ValueError):
            grasp_delta_from_values((0, math.nan, 0), (0, 0, 0))


if __name__ == "__main__":
    unittest.main()

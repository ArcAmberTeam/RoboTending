import math
import unittest

import numpy as np

from robot_model import (
    FINGER_TRAVEL_M,
    MOTOR_TO_URDF,
    RobotModel,
    load_stl,
    observation_to_urdf,
)


class RobotModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RobotModel()

    def test_official_model_and_all_visual_meshes_are_complete(self):
        self.assertEqual(self.model.root.get("name"), "ReBot_Arm_DM")
        self.assertEqual(self.model.root_link, "base_link")
        self.assertEqual(len(self.model.links), 10)
        self.assertEqual(len(self.model.joints), 9)
        self.assertEqual(sum(joint.kind == "revolute" for joint in self.model.joints.values()), 6)
        self.assertEqual(len(self.model.triangles), 34)
        for path, triangles in self.model.triangles.items():
            self.assertTrue(path.is_file(), path)
            self.assertGreater(triangles.shape[0], 0, path)
            self.assertEqual(triangles.shape[1:], (3, 3))
            self.assertTrue(np.isfinite(triangles).all(), path)

    def test_raw_motor_degrees_map_directly_to_urdf_radians(self):
        observation = {f"{motor}.pos": 90.0 for motor in MOTOR_TO_URDF}
        observation["gripper.pos"] = -2.5
        mapped = observation_to_urdf(observation)
        for urdf_name in MOTOR_TO_URDF.values():
            self.assertAlmostEqual(mapped[urdf_name], math.pi / 2)
        self.assertAlmostEqual(mapped["finger_left"], FINGER_TRAVEL_M / 2)

    def test_gripper_is_closed_at_zero_and_clamped_to_official_travel(self):
        self.assertEqual(observation_to_urdf({"gripper.pos": 0.0})["finger_left"], 0.0)
        self.assertEqual(observation_to_urdf({"gripper.pos": -5.0})["finger_left"], FINGER_TRAVEL_M)
        self.assertEqual(observation_to_urdf({"gripper.pos": -20.0})["finger_left"], FINGER_TRAVEL_M)
        self.assertEqual(observation_to_urdf({"gripper.pos": 1.0})["finger_left"], 0.0)

    def test_forward_kinematics_is_finite_and_right_finger_mimics_left(self):
        transforms = self.model.forward_kinematics({"finger_left": 0.02})
        self.assertEqual(set(transforms), set(self.model.links))
        for transform in transforms.values():
            self.assertEqual(transform.shape, (4, 4))
            self.assertTrue(np.isfinite(transform).all())
            np.testing.assert_allclose(transform[3], (0.0, 0.0, 0.0, 1.0))
        self.assertAlmostEqual(transforms["finger_left_link"][1, 3] - transforms["end_link"][1, 3], 0.02)
        self.assertAlmostEqual(transforms["finger_right_link"][1, 3] - transforms["end_link"][1, 3], -0.02)

    def test_zero_pose_has_physically_reasonable_metric_bounds(self):
        transforms = self.model.forward_kinematics({})
        vertices = []
        for link, visuals in self.model.links.items():
            for visual in visuals:
                transform = transforms[link] @ visual.origin
                triangles = self.model.triangles[visual.mesh_path]
                homogeneous = np.concatenate(
                    (triangles.reshape(-1, 3), np.ones((triangles.shape[0] * 3, 1))), axis=1
                )
                vertices.append((homogeneous @ transform.T)[:, :3])
        bounds = np.concatenate(vertices)
        span = np.ptp(bounds, axis=0)
        self.assertTrue(np.all(span > 0.1))
        self.assertTrue(np.all(span < 1.0), span)
        # The official DM zero pose is a folded horizontal reach, not upright.
        self.assertGreater(bounds[:, 2].max(), 0.2)
        self.assertLess(bounds[:, 2].max(), 0.8)


if __name__ == "__main__":
    unittest.main()

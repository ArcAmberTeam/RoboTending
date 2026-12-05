import unittest
from dataclasses import replace
from unittest.mock import patch

import cv2
import numpy as np

from camera_calibration import estimate_tag_pose
from test_whole_arm_servo import projected_measurement
from visual_servo import ServoConfig, TagMeasurement


class PoseFallbackTests(unittest.TestCase):
    def test_nan_ippe_uses_validated_planar_fallback(self):
        original = cv2.solvePnP
        methods = []

        def solve(*args, **kwargs):
            methods.append(kwargs['flags'])
            if kwargs['flags'] == cv2.SOLVEPNP_IPPE_SQUARE:
                return True, np.full((3, 1), np.nan), np.full((3, 1), np.nan)
            return original(*args, **kwargs)

        with patch('camera_calibration.cv2.solvePnP', side_effect=solve):
            rotation, position = estimate_tag_pose(ServoConfig(), projected_measurement((.02, .01, .3)))
        np.testing.assert_allclose(position, (.02, .01, .3), atol=1e-7)
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-8)
        self.assertEqual(methods, [cv2.SOLVEPNP_IPPE_SQUARE, cv2.SOLVEPNP_ITERATIVE])

    def test_actual_jetson_failure_corners_produce_finite_pose(self):
        corners = ((302.22256113055863, 293.01096780097305), (409.2212546449509, 293.7343073351827),
                   (409.220470814714, 186.25765935445148), (302.2216523005372, 186.98278971627494))
        measurement = TagMeasurement.from_dict({'id': 0, 'center': np.mean(corners, axis=0), 'corners': corners,
                                              'size_px': 107., 'image_width': 640, 'image_height': 480, 'timestamp': 1.})
        rotation, position = estimate_tag_pose(ServoConfig(), measurement)
        self.assertTrue(np.all(np.isfinite(rotation)))
        np.testing.assert_allclose(position, (.016561761044136213, -.0000016543097910365408, .24356542389066219), atol=1e-6)

    def test_both_bad_solutions_are_rejected(self):
        measurement = projected_measurement((.02, .01, .3))
        for position in (np.full((3, 1), np.nan), np.array([[0.], [0.], [-.3]]), np.array([[1.], [1.], [.3]])):
            with self.subTest(position=position), patch('camera_calibration.cv2.solvePnP', return_value=(True, np.zeros((3, 1)), position)):
                with self.assertRaises(ValueError):
                    estimate_tag_pose(ServoConfig(), measurement)

    def test_degenerate_quad_never_reaches_solver(self):
        measurement = replace(projected_measurement((0., 0., .3)), corners=((100., 100.),) * 4)
        with patch('camera_calibration.cv2.solvePnP') as solve:
            with self.assertRaises(ValueError):
                estimate_tag_pose(ServoConfig(), measurement)
        solve.assert_not_called()


if __name__ == '__main__':
    unittest.main()

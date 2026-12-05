"""Replay short camera histories for the ROS 2 tracker."""

import unittest

import numpy as np

from robotending_core.approach.tag_feedback import filtered_pixels


class PixelFeedbackTest(unittest.TestCase):
    def test_clean_linear_motion_is_measured_at_the_last_frame(self):
        stamps = [0.0, 0.034, 0.064, 0.097, 0.131]
        points = [np.array([160.0, -80.0]) + stamp * np.array([115.0, 25.0]) for stamp in stamps]
        center, stable = filtered_pixels(list(zip(stamps, points)), 0.0)
        self.assertTrue(stable)
        np.testing.assert_allclose(center, points[-1])

    def test_moving_window_rejects_one_false_center(self):
        samples = [(i / 30.0, [4.0 * i, -1.0 * i]) for i in range(5)]
        samples[2] = (samples[2][0], [-52.0, 133.0])
        center, stable = filtered_pixels(samples, 0.0)
        self.assertTrue(stable)
        np.testing.assert_allclose(center, samples[-1][1])

    def test_static_target_does_not_follow_a_spike(self):
        samples = [(i / 30.0, [102.0, -54.0]) for i in range(5)]
        samples[-1] = (samples[-1][0], [240.0, 158.0])
        center, stable = filtered_pixels(samples, 0.0)
        self.assertTrue(stable)
        np.testing.assert_allclose(center, samples[0][1])

    def test_abrupt_or_excessively_fast_motion_is_not_treated_as_stable(self):
        for points in ([0, 0, 0, 16, 16], [0, 25, 50, 75, 100]):
            with self.subTest(points=points):
                samples = [(i / 30.0, [x, 0.0]) for i, x in enumerate(points)]
                self.assertFalse(filtered_pixels(samples, 0.0)[1])

    def test_motion_fit_requires_recent_samples(self):
        samples = [(i * 0.09, [4.0 * i, 0.0]) for i in range(5)]
        self.assertFalse(filtered_pixels(samples, 0.0)[1])
        self.assertIsNone(filtered_pixels(samples, 0.30))


if __name__ == "__main__":
    unittest.main()

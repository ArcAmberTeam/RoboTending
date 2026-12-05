"""Regressions for losing a checked IK route during camera or collision feedback."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from robotending.approach.tag_detour import DetourStep
from robotending.approach.tag_tracking import TagTracker


class RecoveryTest(unittest.TestCase):
    def test_interrupted_accepted_path_can_be_planned_again(self):
        tracker = Mock()
        tracker.take_result.return_value = 1.0
        tracker.detour_seed_matches.return_value = True
        tracker.detour_path = []
        result = Mock()
        result.exception.return_value = None
        result.result.return_value.valid = True
        seed, error = np.zeros(6), np.array([22., -45.])
        paths = (np.stack((np.zeros(6), np.ones(6))), np.zeros((3, 6)))
        TagTracker.on_model_segment_checked(tracker, result, 2, seed, error, .35, paths, 2)
        self.assertIsNone(tracker.segment_trial)
        self.assertEqual(len(tracker.detour_path), 1)
        np.testing.assert_array_equal(tracker.detour_path[0], paths[0][-1])
        self.assertIs(tracker.segment_alternates[3][0], paths[1])
        tracker.pixel_active = None
        tracker.generation = 2
        TagTracker.interrupt_nearby_step(tracker)
        self.assertFalse(tracker.detour_path)
        self.assertIsNone(tracker.segment_trial)

    def test_corner_collision_rechecks_alternate_from_same_seed(self):
        t = Mock()
        t.take_result.return_value = 10.0
        t.approaching = True
        t.approach_sample_ready.return_value = True
        t.detour_seed_matches.return_value = True
        seed, error, paths = np.zeros(6), np.array([30., 60.]), (np.zeros((4, 6)),)
        t.segment_alternates = seed, error, .38, paths
        step = DetourStep(seed, seed, error, .38)
        f = Mock()
        f.exception.return_value = None
        f.result.return_value = SimpleNamespace(valid=False, contacts=[])
        TagTracker.on_pixel_check(t, f, 1, step, (), False)
        t.check_model_segment.assert_called_once_with(10.0, seed, error, .38, paths, 0)
        t.send_waypoint.assert_not_called()

#!/usr/bin/env python3
"""Tests of AppleTracker and AppleMap, without ROS."""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from apple_tracker import AppleMap, AppleTracker  # noqa: E402

# Two apples of a bunch, 10 cm apart, in the camera frame.
CHOSEN = np.array([0.0, 0.0, 0.5])
NEIGHBOUR = np.array([0.0, -0.1, 0.45])


class AppleTrackerTest(unittest.TestCase):
    def test_starts_with_the_apple_nearest_the_target(self):
        tracker = AppleTracker()
        position = tracker.update([NEIGHBOUR, CHOSEN], 0.0, CHOSEN + 0.03)
        np.testing.assert_array_equal(position, CHOSEN)

    def test_restarts_with_the_target_after_losing_the_apple(self):
        tracker = AppleTracker(lost_timeout=1.0)
        tracker.update([NEIGHBOUR, CHOSEN], 0.0, CHOSEN)
        # The apple is unseen for longer than lost_timeout. The neighbour is
        # closer to the camera, so it would be taken without the target.
        position = tracker.update([NEIGHBOUR, CHOSEN + 0.04], 1.5, CHOSEN)
        np.testing.assert_array_equal(position, CHOSEN + 0.04)

    def test_waits_for_an_apple_near_the_target(self):
        tracker = AppleTracker()
        self.assertIsNone(tracker.update([NEIGHBOUR], 0.0, CHOSEN, 0.1))


class AppleMapTest(unittest.TestCase):
    def test_averages_sightings_of_the_same_apple(self):
        apple_map = AppleMap(merge_distance=0.05)
        for offset in (-0.01, 0.0, 0.01):
            apple_map.add(CHOSEN + offset)
            apple_map.add(NEIGHBOUR)
        np.testing.assert_allclose(apple_map.positions(min_sightings=3),
                                   [CHOSEN, NEIGHBOUR])

    def test_leaves_out_apples_seen_too_rarely(self):
        apple_map = AppleMap()
        apple_map.add(CHOSEN)
        self.assertEqual(len(apple_map.positions(min_sightings=2)), 0)
        apple_map.clear()
        self.assertEqual(len(apple_map.positions()), 0)

if __name__ == '__main__':
    unittest.main()

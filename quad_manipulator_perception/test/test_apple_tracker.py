#!/usr/bin/env python3
"""Tests of the apple tracker's detection, tracking and map, without ROS."""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from apple_tracker import (AppleDetector, AppleMap,  # noqa: E402
                           AppleTracker)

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


# A pinhole camera like the drones' one.
FX = FY = 320.0
CX, CY = 320.0, 240.0


def render(centre, radius, width=640, height=480, wall=3.0,
           wall_colour=(40, 160, 40)):
    """An RGB-D image of a red sphere in front of a wall at depth wall."""
    v, u = np.mgrid[0:height, 0:width]
    rays = np.dstack(((u - CX) / FX, (v - CY) / FY, np.ones(u.shape)))
    # Where the ray t * ray hits the sphere, nearest first.
    a = np.einsum('ijk,ijk->ij', rays, rays)
    b = -2 * rays @ centre
    c = centre @ centre - radius**2
    disc = b**2 - 4 * a * c
    hit = disc >= 0
    t = np.where(hit, (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a), np.nan)
    depth = np.where(hit, t * rays[..., 2], wall).astype(np.float32)
    rgb = np.zeros((height, width, 3), np.uint8)
    rgb[...] = wall_colour
    rgb[hit] = (200, 60, 40)
    return rgb, depth


class OutlineRadiusTest(unittest.TestCase):
    def test_estimates_the_radius_of_an_apple(self):
        for centre in ([0.0, 0.0, 0.6], [0.15, -0.1, 0.9]):
            for radius in (0.03, 0.036):
                rgb, depth = render(np.array(centre), radius)
                [(found, estimate)] = AppleDetector(
                    radius=0.03, max_distance=1.5).detect_spheres(
                        rgb, depth, FX, FY, CX, CY)
                np.testing.assert_allclose(found, centre, atol=0.01)
                self.assertAlmostEqual(estimate, radius, delta=0.002,
                                       msg='at %s' % (centre,))

    def test_leaves_out_a_background_of_the_same_colour(self):
        # Such as soil behind a low apple.
        centre = np.array([0.0, 0.05, 0.7])
        rgb, depth = render(centre, 0.03, wall=0.8,
                            wall_colour=(150, 90, 50))
        spheres = AppleDetector(radius=0.03, max_distance=1.5).detect_spheres(
            rgb, depth, FX, FY, CX, CY)
        [(found, estimate)] = [s for s in spheres
                               if np.linalg.norm(s[0] - centre) < 0.01]
        self.assertAlmostEqual(estimate, 0.03, delta=0.002)

    def test_map_takes_the_median_radius(self):
        apple_map = AppleMap()
        for radius in (0.029, 0.031, 0.05):
            apple_map.add(CHOSEN, radius)
        apple_map.add(CHOSEN)
        [(position, radius, sightings)] = apple_map.spheres()
        np.testing.assert_allclose(position, CHOSEN)
        self.assertAlmostEqual(radius, 0.031)
        self.assertEqual(sightings, 4)


if __name__ == '__main__':
    unittest.main()

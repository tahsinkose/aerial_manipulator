#!/usr/bin/env python3
"""Tests of AppleDatabase and its YAML file, without ROS."""
import os
import sys
import tempfile
import unittest

import numpy as np
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from apple_db import (AppleDatabase, read_apples,  # noqa: E402
                      write_atomically)

APPLE = np.array([11.5, -2.1, 0.9])


class AppleDatabaseTest(unittest.TestCase):
    def test_merges_an_apple_that_two_robots_saw(self):
        database = AppleDatabase(merge_distance=0.05)
        database.update('uav1', [(APPLE, 0.030, 30)])
        database.update('uav2', [(APPLE + 0.02, 0.034, 10),
                                 (APPLE + [0, 0.2, 0], 0.031, 5)])
        apples = database.merged()
        self.assertEqual(len(apples), 2)
        [both] = [a for a in apples if len(a['seen_by']) == 2]
        self.assertEqual(both['seen_by'], ['uav1', 'uav2'])
        self.assertEqual(both['sightings'], 40)
        # Weighted by sightings.
        np.testing.assert_allclose(both['position'], APPLE + 0.005)
        self.assertAlmostEqual(both['radius'], 0.030)

    def test_replaces_a_robots_earlier_map(self):
        database = AppleDatabase()
        database.update('uav1', [(APPLE, 0.03, 5)])
        database.update('uav1', [(APPLE + 0.01, 0.03, 9)])
        [apple] = database.merged()
        self.assertEqual(apple['sightings'], 9)
        np.testing.assert_allclose(apple['position'], APPLE + 0.01)

    def test_unknown_radius(self):
        database = AppleDatabase()
        database.update('uav1', [(APPLE, float('nan'), 5)])
        [apple] = database.to_yaml()['apples']
        self.assertIsNone(apple['shape']['radius'])

    def test_yaml_round_trip(self):
        database = AppleDatabase()
        database.update('uav1', [(APPLE, 0.0312, 12), (APPLE + 1, 0.029, 7)])
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, 'maps', 'apples.yaml')
            write_atomically(path, database.to_yaml())
            self.assertEqual(os.listdir(os.path.dirname(path)),
                             ['apples.yaml'])
            with open(path) as stream:
                document = yaml.safe_load(stream)
        self.assertEqual(document['frame'], 'earth')
        first = document['apples'][0]
        self.assertEqual(first['transform']['rotation'],
                         {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0})
        self.assertEqual(first['shape'], {'type': 'sphere', 'radius': 0.0312})
        self.assertEqual(first['seen_by'], ['uav1'])
        # Read back, as when keeping the apples of an earlier run.
        again = AppleDatabase()
        again.update('earlier', read_apples(document))
        self.assertEqual(again.to_yaml(), dict(document, apples=[
            dict(a, seen_by=['earlier']) for a in document['apples']]))


if __name__ == '__main__':
    unittest.main()

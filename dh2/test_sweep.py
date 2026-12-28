import math
import unittest

import numpy as np

from dh2.sweep import footprint, path_samples, sweep


class SweepTest(unittest.TestCase):
    def test_signed_travel_separates_initial_overlap(self):
        points = np.array([[0, 0], [.35, 0], [-.35, 0], [.3, .3]])
        for distance in (.5, -.3):
            result = sweep(points, path_samples([0, 0], 0, 0, 0, distance), [.2, .2, .15], 0)
            self.assertEqual(result['initial'], 1)
            self.assertEqual(result['roll'], 1)
            self.assertAlmostEqual(result['first_roll_m'], math.copysign(.16, distance))

    def test_stationary_scan_covers_intermediate_positions(self):
        path = list(path_samples([0, 0], 0, 0, math.radians(60), 0))
        points = np.array([[.3, .035], [-.3, .035]])
        dims = [.31, .31, .02]
        self.assertFalse(footprint(points, *path[-1][:3], dims, 0).any())
        self.assertEqual(sweep(points, path, dims, 0)['steer'], 2)
        self.assertLess(path[-1][0][1], -.08)

    def test_constant_turn_matches_axle_circle(self):
        angle = math.radians(30)
        path = list(path_samples([0, 0], angle / 2, angle, angle, .5))
        radius = .16 / math.sin(angle / 2)
        for xy, heading, *_ in path:
            self.assertAlmostEqual(np.linalg.norm(xy - [0, radius]), radius, places=4)
        self.assertGreater(heading, 0)

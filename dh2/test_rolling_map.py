import math
import unittest

import numpy as np
from osgar.lib import quaternion as quat

from dh2.rolling_map import RollingMap, bumper_cells


class RollingMapTest(unittest.TestCase):
    def setUp(self):
        self.grid = RollingMap()
        self.grid.center(1, [0, 0])
        self.points = np.tile([.025, .275, 0], (8, 1))

    def test_vote_once_per_capture_and_retain_during_blind_interval(self):
        grid = self.grid
        grid.observe(1, self.points[:7])
        for t in range(2, 7):
            grid.observe(t, self.points)
            grid.observe(t, self.points)
        grid.observe(7, np.empty((0, 3)))
        grid.observe(8, self.points - [0, 0, .13])
        self.assertEqual(grid.hits.sum(), 5)
        self.assertEqual(grid.elevation[65, 60], 0)
        frame = grid.snapshot(10_000_006, 10_000_006, np.zeros(3),
                              quat.euler_to_quaternion(math.pi / 2, 0, 0), False)
        xy, ages = bumper_cells(frame)
        np.testing.assert_allclose(xy, [[.275, -.025]])
        np.testing.assert_allclose(ages, [10])
        self.assertFalse(len(bumper_cells(dict(frame, orientation=quat.identity()))[0]))

    def test_shift_eviction_and_segment_reset(self):
        grid = self.grid
        grid.observe(1, self.points)
        grid.center(1, [.051, -.01])
        self.assertEqual(grid.hits[66, 59], 1)
        self.assertAlmostEqual(grid.elevation[66, 59], .13)
        self.assertEqual(grid.last[66, 59], 1)
        grid.center(1, [3.1, 0])
        grid.center(1, [0, 0])
        self.assertFalse(grid.hits.any())
        self.assertTrue(np.isnan(grid.elevation).all())
        grid.observe(2, self.points)
        grid.center(2, [0, 0])
        self.assertFalse(grid.hits.any())
        self.assertEqual(grid.last.max(), -1)

    def test_floor_and_overhead_are_not_obstacles(self):
        self.grid.observe(1, np.vstack((self.points - [0, 0, .12], self.points + [0, 0, .5])))
        self.assertFalse(self.grid.hits.any())
        self.assertAlmostEqual(self.grid.elevation[65, 60], .01)

import unittest

import numpy as np
from osgar.lib import quaternion as quat

from dh2.rolling_map import Grid, nearby, obstacles


class RollingMapTest(unittest.TestCase):
    def test_memory_survives_blind_scan_and_window_shift(self):
        grid = Grid()
        grid.center([0, 0])
        pose = np.zeros(3), quat.identity()
        points = np.tile([.32, -.02], (100, 1))
        grid.observe(points, 1)
        self.assertEqual(nearby(grid.snapshot(1, pose, 0, 'test'))['recent'], 0)
        grid.observe(points, 2)
        grid.center([.11, -.09])
        grid.observe(np.empty((0, 2)), 30)
        frame = grid.snapshot(30, pose, 0, 'test')
        self.assertEqual(nearby(frame)['remembered'], 1)
        self.assertEqual(nearby(frame)['youngest_s'], 28)
        turned = np.zeros(3), quat.from_axis_angle([0, 0, 1], np.pi / 2)
        self.assertEqual(nearby(grid.snapshot(30, turned, 0, 'test'))['remembered'], 0)
        grid.center([4, 0])
        grid.center([0, 0])
        self.assertFalse(grid.count.any())
        self.assertEqual(nearby(frame)['remembered'], 1)

    def test_indoor_floor_and_ten_centimetre_step(self):
        k = np.array([[400, 0, 320], [0, 400, 200], [0, 0, 1]])
        pose = np.zeros(3), quat.identity()
        depth = np.zeros((400, 640))
        self.assertIsNone(obstacles(depth, pose, k)[1])
        depth[300:] = 290 * 400 / np.arange(100, 200)[:, None]
        self.assertEqual(len(obstacles(depth, pose, k)[0]), 0)
        depth[280:320, 290:350] = 190 * 400 / np.arange(80, 120)[:, None]
        xy, level = obstacles(depth, pose, k)
        self.assertAlmostEqual(level, -.13)
        self.assertGreater(len(xy), 100)
        self.assertTrue(np.all(xy[:, 0] > .8))

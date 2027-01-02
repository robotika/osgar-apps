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

    def test_low_support_requires_connected_cells_in_front(self):
        grid = self.grid
        position = np.zeros(3)
        q = quat.identity()
        points = np.repeat([[.525, y, -.03] for y in (.025, .075, .125)], 8, axis=0)
        for t in range(5):
            grid.observe(t, points + [0, 0, .1])
        self.assertFalse(grid.front_blocked(position, q))
        for t in range(5, 10):
            grid.observe(t, points[:-8])
        self.assertFalse(grid.front_blocked(position, q))
        for t in range(10, 15):
            grid.observe(t, points[-8:])
        self.assertTrue(grid.front_blocked(position, q))
        self.assertFalse(grid.front_blocked(position, quat.euler_to_quaternion(math.pi / 2, 0, 0)))
        grid.center(1, [.15, 0])
        self.assertTrue(grid.front_blocked(np.array([.15, 0, 0]), q))
        grid.center(2, [.15, 0])
        self.assertFalse(grid.front_blocked(position, q))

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

    def test_tilted_floor_and_step_keep_odometry_xy(self):
        position = np.array([.3, -.4, 0])
        for pitch in (-.35, .35):
            with self.subTest(pitch=pitch):
                q = quat.euler_to_quaternion(.7, pitch, .2)
                grid = RollingMap()
                grid.center(1, position)
                for t, height in enumerate([0, .12]):
                    point = position + quat.rotate_vector([1., .2, height - .13], q)
                    grid.observe(t, np.tile(point, (8, 1)), front_pose=(position, q))
                    x, y = np.floor(point[:2] / grid.resolution).astype(int) - grid.origin
                    self.assertAlmostEqual(grid.elevation[y, x], height)
                    self.assertEqual(grid.hits[y, x], t)

    def test_uniform_climb_only_triggers_horizontal_model(self):
        q = quat.euler_to_quaternion(0, -.25, 0)
        points = np.tile(quat.rotate_vector([1., 0, -.13], q), (8, 1))
        self.grid.observe(1, points)
        self.assertEqual(self.grid.hits.sum(), 1)
        self.grid.observe(2, points, front_pose=(np.zeros(3), q))
        self.assertEqual(self.grid.hits.sum(), 1)

    def test_depth_fit_on_grade_change_with_step(self):
        for slope in [-.06, .06]:
            with self.subTest(slope=slope):
                position = np.array([.3, -.4, 0])
                q = quat.euler_to_quaternion(.8, -.2, .15)
                grid = RollingMap(estimate_ground=True)
                grid.center(1, position)
                x, y = np.meshgrid(np.linspace(.75, 1.3, 10), np.linspace(-.3, .3, 8))
                z = -.13 + slope * (x - .16)
                floor = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
                step = np.tile([1., 0, slope * .84], (8, 1))
                points = np.vstack((floor, step)) @ np.asarray(quat.rotation_matrix(q)).T + position
                grid.observe(1, points, front_pose=(position, q))
                self.assertAlmostEqual(grid.grade, slope)
                self.assertEqual(grid.hits.sum(), 1)
                grid.observe(2, np.empty((0, 3)), front_pose=(position, q))
                self.assertIsNone(grid.grade)
                self.assertEqual(grid.hits.sum(), 1)

    def test_sparse_or_narrow_ground_falls_back_to_tilt(self):
        grid = RollingMap(estimate_ground=True)
        for t, points in enumerate([np.tile([1., 0, -.1], (30, 1)), np.empty((0, 3))]):
            grid.observe(t, np.vstack((points, self.points)), front_pose=(np.zeros(3), quat.identity()))
            self.assertIsNone(grid.grade)
            self.assertEqual(grid.hits.sum(), t + 1)

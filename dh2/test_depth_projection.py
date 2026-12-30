import math
import unittest

import numpy as np
from osgar.lib import quaternion as quat

from dh2.depth_projection import Trajectory, alignment, project


def sample(t, x, yaw=0, integrated=True):
    return dict(data_time_us=t, pose3d=[[x, 0, 0], quat.euler_to_quaternion(yaw, 0, 0)],
                pose_quality=dict(geometry_id='test', integrated=integrated))


class ProjectionTest(unittest.TestCase):
    def test_interpolate_joint_then_rotate_camera_offset(self):
        poses = Trajectory([sample(0, 0), sample(100000, 1, math.pi / 2)], 'test')
        _, p, q = poses.at(50000)
        depth = np.zeros((400, 640), dtype=np.uint16)
        depth[0, 0] = 1000
        xyz = project(depth, np.eye(3), [.21, .0375, .16], p, q)
        np.testing.assert_allclose(xyz, [[.5 + 1.1725 / math.sqrt(2), 1.2475 / math.sqrt(2), .16]])

    def test_axial_depth_and_axes(self):
        depth = np.zeros((400, 640), dtype=np.uint16)
        depth[100, 100:116:4] = [299, 2000, 3001, 0]
        k = np.array([[400, 0, 304], [0, 400, 200], [0, 0, 1]])
        xyz = project(depth, k, [0, 0, 0], [1, 0, 0], quat.identity())
        np.testing.assert_allclose(xyz, [[3, 1, .5]])
        with self.assertRaises(ValueError):
            project(depth.T, k, [0]*3, [0]*3, quat.identity())

    def test_no_extrapolation_or_interpolation_across_breaks(self):
        poses = Trajectory([sample(1, 0), sample(100001, 1, integrated=False),
                            sample(200001, 2), sample(600001, 3)], 'test')
        for t in (0, 50001, 300001, 600002):
            self.assertIsNone(poses.at(t))
        self.assertNotEqual(poses.at(1)[0], poses.at(100001)[0])
        self.assertEqual(poses.at(150001)[1][0], 1.5)
        with self.assertRaises(ValueError):
            Trajectory([sample(1, 0)], 'other')
        with self.assertRaises(ValueError):
            Trajectory([sample(1, 0), sample(1, 1)], 'test')

    def test_static_surface_during_translation(self):
        points = [np.array([[1., 0, .1]])] * 2
        origins = np.array([[0., 0, 0], [.2, 0, 0]])
        count, before, after = alignment(points, origins, [np.eye(3)] * 2)
        self.assertEqual(count, 2)
        self.assertAlmostEqual(before, 200)
        self.assertAlmostEqual(after, 0)

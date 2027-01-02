import unittest
from unittest.mock import Mock

import numpy as np

from dh2.map_node import UNKNOWN_MM, MapNode, unpack_snapshot
from matty.camera import robot_calibration


class MapNodeTest(unittest.TestCase):
    def setUp(self):
        self.bus = Mock()
        self.node = MapNode(dict(env={'OSGAR_LOGS_PREFIX': 'm04-'}, period=.2, estimate_ground=True), self.bus)
        self.geometry = robot_calibration('m04-')['geometry_id']

    def pose(self, t, x=0., integrated=True):
        self.node.on_pose(dict(data_time_us=t, pose3d=[[x, 0., 0.], [0., 0., 0., 1.]],
                               pose_quality=dict(geometry_id=self.geometry, integrated=integrated)))

    def depth(self, t, mm=700):
        self.node.on_depth_frame(dict(depth_capture_time_us=t, depth=np.full((400, 640), mm, dtype=np.uint16)))

    def test_wait_for_bracket_and_publish_on_capture_clock(self):
        self.depth(50_000)
        self.pose(100_000)
        self.depth(150_000)
        self.bus.publish_bundle.assert_not_called()
        self.pose(200_000, .1)
        first = self.bus.publish_bundle.call_args.args[1]
        self.assertEqual(first['metadata']['pose3d'][0][0], .05)
        self.assertEqual(first['hits'].max(), 1)
        self.depth(150_000)
        self.depth(140_000)
        self.depth(200_000)
        self.pose(400_000)
        self.assertEqual(self.bus.publish_bundle.call_count, 1)
        self.depth(350_000)
        self.assertEqual(self.bus.publish_bundle.call_count, 2)
        self.assertEqual(first['hits'].max(), 1)
        self.assertEqual(self.bus.publish_bundle.call_args.args[1]['metadata']['data_time_us'], 350_000)

    def test_blockage_published_between_snapshots_after_warmup(self):
        self.node = MapNode(dict(env={'OSGAR_LOGS_PREFIX': 'm05-'}, report_blockage=True), self.bus)
        self.geometry = robot_calibration('m05-')['geometry_id']
        self.assertTrue(self.geometry.startswith('1844301091A3BD0800:'))
        for i in range(7):
            self.pose(i * 50000)
            self.depth(i * 50000, mm=400 if i else 0)
        self.assertEqual(self.bus.publish_bundle.call_count, 1)
        self.assertEqual(self.bus.publish.call_count, 2)
        self.bus.publish.assert_called_with('front_blocked', True)

    def test_discontinuity_discards_crossing_frame_and_resets_grid(self):
        self.pose(0)
        self.depth(0)
        self.depth(50_000)
        self.pose(100_000, integrated=False)
        self.assertEqual(self.bus.publish_bundle.call_count, 1)
        self.depth(100_000, mm=0)
        self.assertEqual(self.bus.publish_bundle.call_count, 2)
        frame = self.bus.publish_bundle.call_args.args[1]
        self.assertEqual(frame['metadata']['segment'], 1)
        self.assertIsNone(frame['metadata']['ground_grade'])
        self.assertTrue((frame['elevation_mm'] == UNKNOWN_MM).all())
        self.assertTrue(np.isnan(unpack_snapshot(frame)['elevation']).all())
        self.assertFalse(frame['hits'].any())
        self.assertTrue((frame['last_us'] == -1).all())

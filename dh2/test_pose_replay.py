import unittest
from datetime import timedelta
from pathlib import Path
from tempfile import TemporaryDirectory

from osgar.lib.serialize import deserialize
from osgar.logger import LogReader, LogWriter, lookup_stream_names

from dh2.pose_replay import ODOMETRY, legacy_imu_offset, output_bus, read_events
from matty.pose3d import POSE_MEMBERS, MattyPose3D
from matty.test_pose3d import config


class PoseReplayTest(unittest.TestCase):
    def test_legacy_offset_uses_last_sample_of_first_nonempty_batch(self):
        events = [(timedelta(seconds=1), 'orientation_list', []),
                  (timedelta(seconds=2), 'orientation_list', [[101.99], [102]]),
                  (timedelta(seconds=3), 'orientation_list', [[102.9]])]
        self.assertEqual(legacy_imu_offset(events), -100)
        with self.assertRaises(ValueError):
            legacy_imu_offset(events[:1])

    def test_requires_odometry_bundle(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'serial.log'
            with LogWriter(filename=str(path), dt=timedelta()) as writer:
                writer.register('serial.raw')
            with self.assertRaisesRegex(ValueError, 'platform.odometry'):
                read_events(path)

    def test_native_bundles_and_repeated_times(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'test.log'
            with LogWriter(filename=str(path), dt=timedelta()) as writer:
                platform = output_bus(writer, 'platform', (*ODOMETRY, 'rotation'))
                platform.register(*ODOMETRY, 'rotation', bundles={'odometry': ODOMETRY})
                oak = output_bus(writer, 'oak', ['orientation_list'])
                oak.register('orientation_list')
                bus = output_bus(writer, 'pose', POSE_MEMBERS)
                node = MattyPose3D(config(), bus)
                samples = [[t, 0, 0, 0, 0, 1] for t in (1, 1.1)]
                for t, distance in [(1, 0), (1.1, 10), (1.1, 20)]:
                    platform.time = bus.time = node.time = timedelta(seconds=t)
                    data = dict(status=128, speed=100, joint_angle=[0], wheel_distances=[distance] * 4)
                    platform.publish('rotation', [0, 0, 0])
                    platform.publish_bundle('odometry', data)
                    node.on_rotation([0, 0, 0])
                    node.on_odometry(data)
                oak.time = bus.time = node.time = timedelta(seconds=1.2)
                oak.publish('orientation_list', samples)
                node.on_orientation_list(samples)
            events = read_events(path)
            self.assertEqual([d['wheel_distances'][0] for _, n, d in events if n == 'odometry'], [0, 10, 20])
            names = lookup_stream_names(str(path))
            sid = names.index('pose.pose_quality') + 1
            with LogReader(str(path), only_stream_id=sid) as log:
                quality = [deserialize(raw) for _, _, raw in log]
            self.assertEqual([q['data_time_s'] for q in quality], [1, 1.1, 1.1])
            self.assertEqual([q['translation_continuous'] for q in quality], [True, True, False])
            self.assertIn('nonpositive_interval', quality[-1]['reasons'])
            self.assertAlmostEqual(node.model.position[0], .01)

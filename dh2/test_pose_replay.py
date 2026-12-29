import unittest
from datetime import timedelta
from pathlib import Path
from tempfile import TemporaryDirectory

from osgar.lib.serialize import deserialize, serialize
from osgar.logger import LogReader, LogWriter, lookup_stream_names

from dh2.pose_replay import ODOMETRY, legacy_imu_offset, output_bus, read_events
from dh2.test_encoder_audit import status_packet, wire
from matty.pose3d import POSE_MEMBERS, MattyPose3D
from matty.test_pose3d import config


class PoseReplayTest(unittest.TestCase):
    def test_legacy_offset_uses_last_sample_of_first_nonempty_batch(self):
        events = [(1, 0, 'rotation', [0, 0, 0]), (1, 0, 'orientation_list', []),
                  (2, 0, 'orientation_list', [[101.99], [102]]), (3, 0, 'orientation_list', [[102.9]])]
        self.assertEqual(legacy_imu_offset(events), -100)
        with self.assertRaises(ValueError):
            legacy_imu_offset(events[:2])

    def test_legacy_serial_preserves_status_order_within_one_read(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'serial.log'
            links = [['serial.raw', 'platform.esp_data']]
            with LogWriter(filename=str(path), dt=timedelta()) as writer:
                writer.write(0, repr(dict(robot=dict(links=links))).encode('ascii'), dt=timedelta())
                serial = writer.register('serial.raw')
                oak = writer.register('oak.orientation_list')
                packets = wire(status_packet()) + wire(status_packet(counter=2, encoders=(10,) * 4))
                writer.write(serial, serialize(packets), dt=timedelta(seconds=1))
                writer.write(oak, serialize([[1, 0, 0, 0, 0, 1]]), dt=timedelta(seconds=1))
            mode, events = read_events(path)
        self.assertEqual(mode, 'legacy_serial')
        self.assertEqual([e[2] for e in events],
                         ['rotation', 'odometry', 'rotation', 'odometry', 'orientation_list'])
        self.assertEqual(events[0][3], [9789, -456, -123])
        self.assertEqual(events[3][3]['wheel_distances'], [10] * 4)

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
            mode, events = read_events(path)
            self.assertEqual(mode, 'native_bundle')
            self.assertEqual([d['wheel_distances'][0] for _, _, n, d in events if n == 'odometry'], [0, 10, 20])
            names = lookup_stream_names(str(path))
            sid = names.index('pose.pose_quality') + 1
            with LogReader(str(path), only_stream_id=sid) as log:
                quality = [deserialize(raw) for _, _, raw in log]
            self.assertEqual([q['data_time_s'] for q in quality], [1, 1.1, 1.1])
            self.assertEqual([q['translation_continuous'] for q in quality], [True, True, False])
            self.assertIn('nonpositive_interval', quality[-1]['reasons'])
            self.assertAlmostEqual(node.model.position[0], .01)

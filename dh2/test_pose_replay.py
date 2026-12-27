import unittest
from datetime import timedelta
from pathlib import Path
from tempfile import TemporaryDirectory

from osgar.logger import LogWriter

from dh2.pose_replay import ODOMETRY, output_bus, read_events
from dh2.scene_check import read_poses
from matty.pose3d import POSE_MEMBERS, MattyPose3D
from matty.test_pose3d import config


class PoseReplayTest(unittest.TestCase):
    def test_native_bundles_and_repeated_times(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'test.log'
            with LogWriter(filename=str(path), dt=timedelta()) as writer:
                platform = output_bus(writer, 'platform', (*ODOMETRY, 'rotation'))
                platform.register(*ODOMETRY, 'rotation', bundles={'odometry': ODOMETRY})
                oak = output_bus(writer, 'oak', ['orientation_list'])
                oak.register('orientation_list')
                bus = output_bus(writer, 'pose', POSE_MEMBERS)
                node = MattyPose3D(dict(config(), imu_time_offset=0), bus)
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
            times, positions, _, continuous = read_poses(path)
            self.assertEqual(list(times), [1, 1.1])
            self.assertAlmostEqual(positions[-1, 0], .01)
            self.assertEqual(continuous, [True, False])

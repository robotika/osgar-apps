import json
import unittest
from datetime import timedelta
from pathlib import Path
from unittest.mock import MagicMock, call

from osgar.bus import BusShutdownException

from matty.camera import robot_calibration
from matty.go import MattyGo
from matty.pose3d import MattyPose3D

CONFIG = json.loads((Path(__file__).parent / 'config/matty-go-cam.json').read_text())['robot']
READY = [('emergency_stop', False), ('bumpers_front', False), ('bumpers_rear', False),
         ('pose2d', [0, 0, 0]), ('data_time_us', 400000), ('pose2d', [100, 0, 0])]
STOP = call('desired_steering', [0, 0])


class MattyGoTest(unittest.TestCase):
    def commands(self, events, **overrides):
        bus = MagicMock()
        bus.listen.side_effect = [(timedelta(seconds=i / 10), name, value)
                                  for i, (name, value) in enumerate(events)] + [BusShutdownException()]
        settings = dict(CONFIG['modules']['app']['init'], initial_pause=0)
        node = MattyGo({**settings, **overrides}, bus)
        node.run()
        return bus.publish.call_args_list

    def test_require_first_pose_and_platform_state(self):
        for name in ['emergency_stop', 'bumpers_front', 'bumpers_rear', 'data_time_us', 'pose2d']:
            self.assertEqual(self.commands([e for e in READY if e[0] != name]), [STOP])
        for name in ['emergency_stop', 'bumpers_front', 'bumpers_rear']:
            self.assertEqual(self.commands([(name, True)] + READY), [STOP])
            self.assertEqual(self.commands(READY + [(name, True), (name, False)]),
                             [call('desired_steering', [150, 0]), STOP])

    def test_distance_reverse_and_articulation(self):
        self.assertEqual(self.commands(READY + [('pose2d', [1100, 0, 0]), ('unexpected', None)]),
                         [call('desired_steering', [150, 0]), STOP])
        self.assertEqual(self.commands(READY, dist=-1), [call('desired_steering', [-150, 0]), STOP])
        self.assertEqual(self.commands(READY, max_speed=0, steering_deg=30),
                         [call('desired_steering', [0, 3000]), STOP])

    def test_optional_forward_map_stop(self):
        blocked = ('front_blocked', True)
        clear = ('front_blocked', False)
        drive = call('desired_steering', [150, 0])
        self.assertEqual(self.commands(READY, stop_on_map=True), [STOP])
        self.assertEqual(self.commands([blocked] + READY, stop_on_map=True), [STOP])
        self.assertEqual(self.commands([clear] + READY + [blocked, ('unexpected', None)], stop_on_map=True),
                         [drive, STOP])
        self.assertEqual(self.commands([blocked] + READY), [drive, STOP])
        self.assertEqual(self.commands([blocked] + READY, dist=-1, stop_on_map=True),
                         [call('desired_steering', [-150, 0]), STOP])

    def test_initial_pause(self):
        pause = CONFIG['modules']['app']['init']['initial_pause']
        self.assertEqual(pause, 2)
        # First pose published at 0.4 s. Further timestamps must not restart the pause.
        waiting = READY + [('data_time_us', 600000)] * 17 + [('pose2d', [500, 0, 0])]
        self.assertEqual(self.commands(waiting, initial_pause=pause), [STOP])
        for name in ['emergency_stop', 'bumpers_front', 'bumpers_rear']:
            events = waiting + [(name, True), (name, False), ('pose2d', [500, 0, 0])]
            self.assertEqual(self.commands(events, initial_pause=pause), [STOP])
        # Baseline at 2.4 s, then 101 mm travel. STOP must precede the unexpected event.
        events = waiting + [('pose2d', [600, 0, 0]), ('pose2d', [701, 0, 0]), ('unexpected', None)]
        self.assertEqual(self.commands(events, initial_pause=pause, dist=.1, timeout=.5),
                         [call('desired_steering', [150, 0]), STOP])

    def test_robot_calibration(self):
        init = CONFIG['modules']['pose']['init']
        node = MattyPose3D(dict(init, env={'OSGAR_LOGS_PREFIX': 'm04-'}), MagicMock())
        self.assertTrue(node.geometry_id.startswith('14442C10116FDAD600:'))
        with self.assertRaises(FileNotFoundError):
            robot_calibration('m999-')
        for prefix in [None, '', '../m04-', 'm04']:
            with self.assertRaises(ValueError):
                robot_calibration(prefix)

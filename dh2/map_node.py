"""Passive live rolling map for Matty."""
from collections import deque

import numpy as np
from osgar.node import Node

from dh2.depth_projection import Trajectory, projection_geometry
from dh2.rolling_map import MIN_FRAMES, RollingMap
from matty.camera import robot_calibration_path

MEMBERS = ('metadata', 'elevation_mm', 'hits', 'last_us')
UNKNOWN_MM = -32768


class MapNode(Node):
    def __init__(self, config, bus):
        super().__init__(config, bus)
        period = config.get('period', .5)
        if not 1e-6 <= period < np.inf:
            raise ValueError('Expected a finite period of at least one microsecond')
        self.period_us = round(period * 1e6)
        path = robot_calibration_path(config.get('env', {}).get('OSGAR_LOGS_PREFIX'))
        geometry_id, self.k, self.offset = projection_geometry(path)
        self.poses = Trajectory((), geometry_id)
        self.grid = RollingMap(estimate_ground=config.get('estimate_ground', False))
        # Bound retained images even if pose integration stops during a run.
        self.pending = deque(maxlen=10)
        self.latest_us = None
        self.report_blockage = config.get('report_blockage', False)
        if self.report_blockage:
            bus.register('front_blocked')
        bus.register('metadata', 'elevation_mm:gz', 'hits:gz', 'last_us:gz', bundles={'snapshot': MEMBERS})

    def on_pose(self, data):
        self.poses.add(data)
        del self.poses.times[:-32]
        del self.poses.samples[:-32]
        self.process_pending()

    def on_depth_frame(self, data):
        t = data['depth_capture_time_us']
        if self.latest_us is not None and t <= self.latest_us:
            return
        self.latest_us = t
        self.pending.append((t, data['depth']))
        self.process_pending()

    def process_pending(self):
        if not self.poses.times:
            return
        while self.pending and self.pending[0][0] <= self.poses.times[-1]:
            t, depth = self.pending.popleft()
            sample = self.poses.at(t)
            if sample is None:
                continue
            frame = self.grid.update_depth(t, depth, sample, self.k, self.offset, self.period_us)
            if self.report_blockage and self.grid.observations >= MIN_FRAMES:
                self.publish('front_blocked', self.grid.front_blocked(*sample[1:]))
            if frame is None:
                continue
            metadata = dict(data_time_us=t, segment=frame['segment'], resolution=self.grid.resolution,
                            origin=frame['origin'].tolist(), ground_grade=self.grid.grade,
                            pose3d=[frame['position'].tolist(), list(frame['orientation'])])
            # NaNs would fail strict array comparison during OSGAR replay.
            mm = np.nan_to_num(np.rint(frame['elevation'] * 1000), nan=UNKNOWN_MM).astype(np.int16)
            self.publish_bundle('snapshot', dict(metadata=metadata, elevation_mm=mm,
                                                 hits=frame['hits'], last_us=frame['last_us']))


def unpack_snapshot(data):
    """Convert a logged mapping.snapshot bundle to the offline renderer's format."""
    meta = data['metadata']
    position, orientation = meta['pose3d']
    mm = data['elevation_mm']
    grade = meta['ground_grade']
    return dict(time_us=meta['data_time_us'], pose_us=meta['data_time_us'], segment=meta['segment'],
                contact=False, ground_grade=np.nan if grade is None else grade,
                origin=np.asarray(meta['origin']), position=np.asarray(position), orientation=orientation,
                elevation=np.where(mm == UNKNOWN_MM, np.nan, mm * .001),
                hits=data['hits'], last_us=data['last_us'])

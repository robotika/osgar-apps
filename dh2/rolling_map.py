"""Matty depth memory in a translating, odometry-aligned window."""

import argparse
from bisect import bisect_right
from pathlib import Path

import numpy as np
from osgar.lib import quaternion as quat
from osgar.logger import LogReaderEx

from dh2.depth_projection import project, projection_inputs

MIN_FRAMES = 5
JOINT_HEIGHT = .13
FRONT_AXLE = .16
MIN_OBSTACLE_HEIGHT = .08


def ground_slope(local):
    """Estimate longitudinal grade relative to the front section, anchored at its axle."""
    x, y, z = local.T
    height = z + JOINT_HEIGHT
    # Keep obstacle-height returns out of the fit and avoid the stereo near limit.
    candidate = (x >= .7) & (abs(y) <= .45) & (abs(height) < MIN_OBSTACLE_HEIGHT)
    if candidate.sum() < 24:
        return None
    x, y = x[candidate], y[candidate]
    grades = height[candidate] / (x - FRONT_AXLE)
    support = abs(grades - np.median(grades)) < .05
    # A single depth stripe or narrow post cannot establish a ground plane.
    if support.sum() < 24 or np.ptp(x[support]) < .2 or np.ptp(y[support]) < .2:
        return None
    return float(np.clip(np.median(grades[support]), -.10, .10))


class RollingMap:
    resolution = .05
    size = 120

    def __init__(self, *, estimate_ground=False):
        self.estimate_ground = estimate_ground
        self.grade = None
        shape = (self.size, self.size)
        self.origin = np.zeros(2, dtype=int)
        self.segment = None
        self.elevation = np.full(shape, np.nan, dtype=np.float32)
        self.hits = np.zeros(shape, dtype=np.uint32)
        self.low_hits = np.zeros(shape, dtype=np.uint32)
        self.observations = 0
        self.last = np.full(shape, -1, dtype=np.int64)
        self.capture_us = None
        self.due = 0

    def center(self, segment, position):
        origin = np.floor(np.asarray(position[:2]) / self.resolution).astype(int) - self.size // 2
        shift = self.origin - origin
        for grid, empty in ((self.elevation, np.nan), (self.hits, 0), (self.low_hits, 0), (self.last, -1)):
            if segment != self.segment or np.any(abs(shift) >= self.size):
                grid.fill(empty)
            elif shift.any():
                grid[:] = np.roll(grid, shift[::-1], axis=(0, 1))
                for axis, delta in enumerate(shift[::-1]):
                    if delta:
                        edge = slice(None, delta) if delta > 0 else slice(delta, None)
                        grid.swapaxes(axis, 0)[edge] = empty
        if segment != self.segment:
            self.observations = 0
            self.capture_us = None
            self.grade = None
        self.segment = segment
        self.origin = origin

    def observe(self, capture_us, xyz, *, front_pose=None):
        """One vote per cell and capture. Heights are relative to the selected plane."""
        if self.capture_us is not None and capture_us <= self.capture_us:
            return
        self.capture_us = capture_us
        cells = np.floor(xyz[:, :2] / self.resolution).astype(int) - self.origin
        inside = ((cells >= 0) & (cells < self.size)).all(axis=1)
        x, y = cells[inside].T
        if self.estimate_ground:
            position, orientation = front_pose
            local = (xyz[inside] - position) @ quat.rotation_matrix(orientation)
            self.grade = ground_slope(local)
            slope = self.grade if self.grade is not None else 0.
            height = (local[:, 2] + JOINT_HEIGHT - slope * (local[:, 0] - FRONT_AXLE)) / np.hypot(1, slope)
        elif front_pose is None:
            height = xyz[inside, 2] + JOINT_HEIGHT
        else:
            # The third rotation column is front-section up in odometry coordinates.
            position, orientation = front_pose
            up = np.asarray(quat.rotation_matrix(orientation))[:, 2]
            height = (xyz[inside] - position) @ up + JOINT_HEIGHT
        ids = y * self.size + x
        # Lowest return in the latest observed frame, including floor and low surfaces.
        low = np.full(self.size**2, np.inf)
        np.minimum.at(low, ids, height)
        seen = np.isfinite(low)
        self.elevation.flat[seen] = low[seen]
        if len(ids):
            self.observations += 1
        above = height >= MIN_OBSTACLE_HEIGHT
        low_ids = ids[above & (height <= .15)]
        self.low_hits.flat[np.bincount(low_ids, minlength=self.size**2) >= 8] += 1
        candidates = ids[above & (height <= .45)]
        supported = np.bincount(candidates, minlength=self.size**2) >= 8
        self.hits.flat[supported] += 1
        self.last.flat[supported] = capture_us

    def front_blocked(self, position, orientation):
        """Three edge-connected low cells within the straight front corridor."""
        y, x = np.where(self.low_hits >= MIN_FRAMES)
        local = local_centres(x, y, self.origin, position, orientation)
        keep = (local[:, 0] >= .22) & (local[:, 0] <= .65) & (abs(local[:, 1]) <= .18)
        cells = set(zip(x[keep], y[keep]))
        # Every connected group of three has a cell with two neighbours.
        return any(sum(neighbour in cells for neighbour in
                       ((i-1, j), (i+1, j), (i, j-1), (i, j+1))) >= 2 for i, j in cells)

    def update_depth(self, t, depth, sample, k, offset, period, *, follow_tilt=False):
        segment, position, orientation = sample
        if segment != self.segment:
            self.due = t
        elif self.capture_us is not None and t <= self.capture_us:
            return None
        self.center(segment, position)
        xyz = project(depth, k, offset, position, orientation)
        nearby = xyz[np.linalg.norm(xyz - position, axis=1) < 1.5]
        front = (position, orientation) if follow_tilt or self.estimate_ground else None
        self.observe(t, nearby, front_pose=front)
        if t >= self.due:
            self.due += ((t - self.due) // period + 1) * period
            return self.snapshot(t, t, position, orientation, False)
        return None

    def snapshot(self, time_us, pose_us, position, orientation, contact):
        return dict(time_us=time_us, pose_us=pose_us, segment=self.segment, contact=contact,
                    ground_grade=np.nan if self.grade is None else self.grade,
                    origin=self.origin.copy(), position=position, orientation=orientation,
                    elevation=self.elevation.copy(), hits=self.hits.copy(), last_us=self.last.copy())


def local_centres(x, y, origin, position, orientation):
    xy = (np.column_stack((x, y)) + origin + .5) * RollingMap.resolution
    yaw = quat.heading(orientation)
    c, s = np.cos(yaw), np.sin(yaw)
    return (xy - position[:2]) @ np.array([[c, -s], [s, c]])


def bumper_cells(frame):
    """Confirmed cell centres near the front bumper, expressed in front-section XY."""
    y, x = np.where(frame['hits'] >= MIN_FRAMES)
    local = local_centres(x, y, frame['origin'], frame['position'], frame['orientation'])
    keep = (abs(local[:, 0] - .28) <= .06) & (abs(local[:, 1]) <= .18)
    ages = (frame['time_us'] - frame['last_us'][y[keep], x[keep]]) / 1e6
    return local[keep], ages


def snapshots(path, pose_dir, calibration, period, *, follow_tilt=False, estimate_ground=False):
    poses, k, offset = projection_inputs(path, pose_dir, calibration)
    grid = RollingMap(estimate_ground=estimate_ground)
    pressed = False
    streams = ['oak.depth_frame[depth,depth_capture_time_us]', 'platform.bumpers_front']
    with LogReaderEx(str(path), streams) as log:
        for stamp, name, data in log:
            if name == 'platform.bumpers_front':
                rising = data and not pressed
                pressed = data
                if not rising:
                    continue
                # A stop can end logging before a following IMU bracket arrives.
                t = round(stamp.total_seconds() * 1e6)
                i = bisect_right(poses.times, t) - 1
                if i < 0 or t - poses.times[i] > 300_000:
                    print(f'No recent pose for bumper at {t / 1e6:.3f} s')
                    continue
                segment, position, orientation = poses.samples[i]
                grid.center(segment, position)
                yield grid.snapshot(t, poses.times[i], position, orientation, True)
                continue

            t = data['depth_capture_time_us']
            sample = poses.at(t)
            if sample is None:
                continue
            frame = grid.update_depth(t, data['depth'], sample, k, offset, period, follow_tilt=follow_tilt)
            if frame is not None:
                yield frame


def render(path, frame):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    scale = RollingMap.resolution
    x, y = frame['origin'] * scale
    span = RollingMap.size * scale
    extent = (x, x + span, y, y + span)
    pos = frame['position'][:2]
    yaw = quat.heading(frame['orientation'])
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c, s], [-s, c]])
    box = np.array([[.22, -.18], [.34, -.18], [.34, .18], [.22, .18]])
    fig, axes = plt.subplots(1, 2, figsize=(11, 5), layout='constrained')
    heights = axes[0].imshow(frame['elevation'], extent=extent, origin='lower',
                             cmap='terrain', vmin=-.1, vmax=.45, interpolation='nearest')
    axes[0].set_title('Latest surface minimum')
    fig.colorbar(heights, ax=axes[0], label='Height above reference plane (m)', shrink=.75)
    ages = np.ma.masked_where(frame['hits'] < MIN_FRAMES, (frame['time_us'] - frame['last_us']) / 1e6)
    memory = axes[1].imshow(ages, extent=extent, origin='lower', cmap='viridis_r',
                            vmin=0, vmax=5, interpolation='nearest')
    axes[1].set_title('Obstacle evidence near the front bumper')
    fig.colorbar(memory, ax=axes[1], label='Age (s)', extend='max', shrink=.75)
    for ax, radius in zip(axes, (1.6, .65)):
        ax.set(xlim=pos[0] + np.array([-radius, radius]), ylim=pos[1] + np.array([-radius, radius]),
               xlabel='Odometry X (m)', ylabel='Odometry Y (m)')
        ax.set_facecolor('#eeeef1')
        ax.add_patch(Polygon(box @ rotation + pos, fill=False, ec='crimson', lw=1.5))
        ax.arrow(*pos, .2*c, .2*s, width=.01, color='#202032', length_includes_head=True)
    label = 'Front contact' if frame['contact'] else 'Map'
    fig.suptitle(f"{label} at {frame['time_us']/1e6:.3f} s   /   {len(bumper_cells(frame)[0])} cells in red box")
    fig.savefig(path, dpi=135)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--poses', type=Path, required=True, help='Matching dh2.pose_replay directory')
    parser.add_argument('--calibration', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    model = parser.add_mutually_exclusive_group()
    model.add_argument('--estimate-ground', action='store_true',
                       help='Fit the grade ahead from depth relative to the tilted front section')
    model.add_argument('--follow-tilt', action='store_true',
                       help='Measure heights perpendicular to the front section at capture time')
    parser.add_argument('--period', type=float, default=.5, help='Snapshot interval in seconds')
    args = parser.parse_args()
    if not 1e-6 <= args.period < np.inf:
        parser.error('Expected a finite period of at least one microsecond')
    frames = list(snapshots(args.log, args.poses, args.calibration, round(args.period * 1e6),
                            follow_tilt=args.follow_tilt, estimate_ground=args.estimate_ground))
    if not frames:
        parser.error('No synchronized map snapshots')
    args.output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output / 'map.npz', resolution=RollingMap.resolution,
                        follow_tilt=args.follow_tilt, estimate_ground=args.estimate_ground,
                        **{key: np.stack([f[key] for f in frames]) for key in frames[0]})
    occupied = sum(len(bumper_cells(frame)[0]) > 0 for frame in frames)
    print(f'{occupied}/{len(frames)} snapshots with evidence near the bumper')
    for i, frame in enumerate(frames):
        if frame['contact'] or i == len(frames) - 1:
            xy, ages = bumper_cells(frame)
            print(f"{frame['time_us']/1e6:.3f} s: {len(xy)} cells near bumper, {sum(ages > .5)} older than 0.5 s")
            render(args.output / f'map-{i:04d}.png', frame)


if __name__ == '__main__':
    main()

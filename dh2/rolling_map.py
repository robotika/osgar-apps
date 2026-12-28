"""Offline indoor obstacle memory from depth and articulated pose logs."""
import argparse
import json
from pathlib import Path

import numpy as np
from osgar.bundle_replay import BundleReplay, read_header
from osgar.lib import quaternion as quat
from osgar.lib.serialize import deserialize
from osgar.logger import LogReader, lookup_stream_names

from dh2.scene_check import camera_pose, pose_at


class Grid:
    resolution = .05
    size = 120

    def __init__(self):
        self.count = np.zeros((self.size, self.size), dtype=np.int32)
        self.last = np.full(self.count.shape, -1., dtype=float)
        self.origin = np.zeros(2, dtype=int)

    def center(self, xy):
        origin = np.floor(np.asarray(xy) / self.resolution).astype(int) - self.size // 2
        shift = self.origin - origin
        for array, empty in [(self.count, 0), (self.last, -1)]:
            array[:] = np.roll(array, shift[::-1], axis=(0, 1))
            for axis, delta in enumerate(shift[::-1]):
                if delta:
                    np.swapaxes(array, axis, 0)[slice(None, delta) if delta > 0 else slice(delta, None)] = empty
        self.origin = origin

    def observe(self, xy, time):
        cells = np.floor(xy / self.resolution).astype(int) - self.origin
        x, y = cells[((cells >= 0) & (cells < self.size)).all(axis=1)].T
        hits = np.bincount(y * self.size + x, minlength=self.count.size).reshape(self.count.shape) >= 3
        self.count[hits] += 1
        self.last[hits] = time

    def snapshot(self, t, pose, segment, event):
        return dict(time=t, segment=segment, event=event, origin=self.origin.copy(),
                    joint=pose[0], orientation=pose[1], count=self.count.copy(), last=self.last.copy())


def obstacles(depth, pose, k):
    # Indoor level-floor model. Estimate only the offset within a narrow floor band.
    v, u = np.mgrid[:depth.shape[0]:3, :depth.shape[1]:3]
    z = depth[::3, ::3] * .001
    valid = (z >= .3) & (z <= 2.)
    u, v, z = u[valid], v[valid], z[valid]
    points = np.column_stack(((u - k[0, 2]) * z / k[0, 0], (v - k[1, 2]) * z / k[1, 1], z))
    p, r = camera_pose(pose, [.21, .0375, .16])
    world = points @ r.T + p
    heights = world[:, 2]
    floor = heights[(np.abs(heights + .13) <= .04) & (z < 1.5)]
    if len(floor) < 80:
        return np.empty((0, 2)), None
    level = float(np.median(floor))
    return world[(heights >= level + .08) & (heights <= level + .45), :2], level


def trajectory(path):
    names = lookup_stream_names(str(path))
    ids = {names.index('pose.' + n) + 1: n for n in ('pose3d', 'pose_quality')}
    rows = []
    segment = 0
    with LogReader(str(path), only_stream_id=list(ids)) as log:
        for _, sid, raw in log:
            if ids[sid] == 'pose3d':
                position, orientation = deserialize(raw)
            else:
                quality = deserialize(raw)
                t = quality['data_time_s']
                if rows and (not quality['integrated'] or t - rows[-1][0] > .3):
                    segment += 1
                if rows and t == rows[-1][0]:
                    rows.pop()
                rows.append((t, position, orientation, segment))
    if not rows or np.any(np.diff([r[0] for r in rows]) <= 0):
        raise ValueError('Missing or unordered pose samples')
    times, positions, rotations, segments = zip(*rows)
    return (np.asarray(times), np.asarray(positions), rotations, np.ones(len(rows), dtype=bool)), segments


def capture_pose(captured, received, poses, segments, segment):
    times = poses[0]
    i = np.searchsorted(times, captured)
    if captured > received or i == len(times) or segments[i] != segment:
        return None
    if times[i] != captured and (i == 0 or segments[i - 1] != segment):
        return None
    return pose_at(captured, poses)


def build(path, pose_dir, k, period):
    directory = pose_dir / path.stem
    if Path(json.loads((directory / 'report.json').read_text())['source']).name != path.name:
        raise ValueError('Pose source does not match recording')
    poses, segments = trajectory(directory / 'pose.log')
    times = poses[0]
    names = lookup_stream_names(str(path))
    with LogReader(str(path)) as log:
        manifests = read_header(log)
    bundled = 'oak.depth_frame' in manifests
    source = 'oak.depth_frame[depth,depth_capture_time_us]' if bundled else 'oak.depth'
    links = [(source, 'mapping.depth'), ('platform.bumpers_front', 'mapping.contact')]
    plan = BundleReplay(names, manifests, 'mapping', links, strict=False)
    snapshots = []
    segment = None
    due = 0
    stats = dict(depth_clock="capture" if bundled else "receipt", no_capture_pose=0,
                 depth=0, no_pose=0, no_floor=0, contacts=0)
    with LogReader(str(path)) as log:
        for stamp, key, value in plan.events(log):
            t = stamp.total_seconds()
            contact = plan.inputs[key] == 'contact'
            if contact and not value:
                continue
            stats['contacts' if contact else 'depth'] += 1
            i = int(np.searchsorted(times, t))
            if i == len(times) or (times[i] != t and (i == 0 or segments[i] != segments[i - 1])):
                stats['no_pose'] += 1
                continue
            pose = pose_at(t, poses)
            if pose is None:
                stats['no_pose'] += 1
                continue
            if segments[i] != segment:
                grid = Grid()
                segment = segments[i]
                due = t
            grid.center(pose[0][:2])
            if contact:
                snapshots.append(grid.snapshot(t, pose, segment, 'front_contact'))
                continue
            # Snapshot and command times stay on the receipt timeline.
            captured, camera_joint, depth = t, pose, value
            if bundled:
                captured = value['depth_capture_time_us'] / 1e6
                depth = value['depth']
                camera_joint = capture_pose(captured, t, poses, segments, segment)
            if depth.shape != (400, 640):
                raise ValueError('Expected 640x400 left-aligned depth')
            if camera_joint is None:
                stats['no_capture_pose'] += 1
            else:
                xy, floor = obstacles(depth, camera_joint, k)
                stats['no_floor'] += int(floor is None)
                grid.observe(xy, captured)
            if t >= due:
                snapshots.append(grid.snapshot(t, pose, segment, 'periodic'))
                due += period
    return snapshots, stats


def nearby(frame):
    """Diagnostic region ahead of the joint, independent of bumper geometry."""
    y, x = np.where(frame['count'] >= 2)
    xy = (np.column_stack((x, y)) + frame['origin'] + .5) * Grid.resolution
    yaw = quat.heading(frame['orientation'])
    c, s = np.cos(yaw), np.sin(yaw)
    ahead, left = ((xy - frame['joint'][:2]) @ np.array([[c, -s], [s, c]])).T
    mask = (ahead >= .15) & (ahead <= .45) & (abs(left) <= .16)
    ages = frame['time'] - frame['last'][y[mask], x[mask]]
    return dict(time=frame['time'], event=frame['event'], segment=int(frame['segment']),
                recent=int(sum(ages <= .5)), remembered=int(sum(ages > .5)),
                youngest_s=float(ages.min()) if len(ages) else None)


def render(path, frames):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, len(frames), figsize=(5 * len(frames), 5), squeeze=False, layout='constrained')
    for ax, frame in zip(axes[0], frames):
        y, x = np.where(frame['count'] >= 2)
        xy = (np.column_stack((x, y)) + frame['origin'] + .5) * Grid.resolution
        age = frame['time'] - frame['last'][y, x]
        joint = frame['joint'][:2]
        yaw = quat.heading(frame['orientation'])
        forward = np.array([np.cos(yaw), np.sin(yaw)])
        for mask, label, color in [(age > .5, 'Remembered', '#cb6027'), (age <= .5, 'Recent', '#226697')]:
            ax.scatter(*xy[mask].T, marker='s', s=15, color=color, label=label)
        ax.arrow(*joint, *(.25 * forward), width=.015, color='black', length_includes_head=True)
        ax.set(xlim=joint[0] + np.array([-1, 1]), ylim=joint[1] + np.array([-1, 1]), aspect='equal',
               xlabel='Odometry X (m)', ylabel='Y (m)', title=f"{frame['event']}   +{frame['time']:.2f} s")
        ax.legend(fontsize=8)
        ax.grid(alpha=.2)
    fig.suptitle(path.parent.name + '   |   Joint and front heading   |   Blank = unknown')
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for name in ['metadata', 'pose-dir', 'output']:
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--period', type=float, default=1.)
    args = parser.parse_args()
    if not np.isfinite(args.period) or args.period <= 0:
        parser.error('Expected positive finite period')
    meta = json.loads(args.metadata.read_text())
    frames = meta['frames']
    if not frames or not all(f['transformation_valid'] and f['intrinsics'] == frames[0]['intrinsics']
                             and (f['width'], f['height']) == (640, 400) for f in frames):
        parser.error('Need stable valid 640x400 depth metadata')
    k = np.asarray(frames[0]['intrinsics'])
    for path in args.logs:
        snapshots, stats = build(path, args.pose_dir, k, args.period)
        if not snapshots:
            raise ValueError('No synchronized snapshots')
        out = args.output / path.stem
        out.mkdir(parents=True, exist_ok=True)
        report = dict(source=str(path), stats=stats, device=meta['factory']['device_id'],
                      period_s=args.period, usable_for_driving=False, snapshots=[nearby(s) for s in snapshots])
        (out / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        np.savez_compressed(out / 'map.npz', resolution=Grid.resolution, intrinsics=k,
                            **{key: np.asarray([s[key] for s in snapshots]) for key in snapshots[0]})
        contacts = [s for s in snapshots if s['event'] == 'front_contact']
        target = contacts[0] if contacts else snapshots[-1]
        earlier = [s for s in snapshots if s['segment'] == target['segment'] and s['time'] < target['time']]
        render(out / 'map.png', earlier[-4::2] + [target])
        print(path.name, stats, len(snapshots), 'snapshots', len(contacts), 'mapped contacts')


if __name__ == '__main__':
    main()

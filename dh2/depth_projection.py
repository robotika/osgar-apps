"""Accumulate left-aligned OAK depth in the Matty joint's initial frame."""

import argparse
import json
from bisect import bisect_left
from pathlib import Path

import numpy as np
from osgar.lib import quaternion as quat
from osgar.logger import LogReaderEx, lookup_config

from matty.camera import OPTICAL_TO_BODY, settings_from_calibration


class Trajectory:
    def __init__(self, poses, geometry_id):
        self.times = []
        self.samples = []
        self.geometry_id = geometry_id
        self.segment = 0
        for pose in poses:
            self.add(pose)

    def add(self, pose):
        quality = pose['pose_quality']
        if quality['geometry_id'] != self.geometry_id:
            raise ValueError('Pose geometry does not match camera calibration')
        t = pose['data_time_us']
        if self.times and t <= self.times[-1]:
            raise ValueError('Expected increasing pose source times')
        if not quality['integrated'] or (self.times and t - self.times[-1] > 300_000):
            self.segment += 1
        xyz, orientation = pose['pose3d']
        self.times.append(t)
        self.samples.append((self.segment, np.asarray(xyz), orientation))

    def at(self, t):
        i = bisect_left(self.times, t)
        if i < len(self.times) and self.times[i] == t:
            return self.samples[i]
        if i == 0 or i == len(self.times):
            return None
        a, p, q = self.samples[i - 1]
        b, r, s = self.samples[i]
        if a != b:
            return None
        u = (t - self.times[i - 1]) / (self.times[i] - self.times[i - 1])
        return a, p + u * (r - p), quat.slerp(q, s, u)


def project(depth, k, offset, position, orientation, stride=4):
    """Return world XYZ in metres. Rectified depth is axial distance in mm."""
    if depth.shape != (400, 640):
        raise ValueError('Expected 640x400 left-aligned depth')
    v, u = np.mgrid[:400:stride, :640:stride]
    z = depth[::stride, ::stride] * .001
    valid = (z >= .3) & (z <= 3.)
    u, v, z = u[valid], v[valid], z[valid]
    rays = np.column_stack(((u - k[0, 2]) * z / k[0, 0], (v - k[1, 2]) * z / k[1, 1], z))
    body = rays @ OPTICAL_TO_BODY.T + offset
    return body @ np.asarray(quat.rotation_matrix(orientation)).T + position


def projection_geometry(calibration):
    settings = settings_from_calibration(calibration)
    k = np.asarray(json.loads(calibration.read_text())['queried']['left_intrinsics_640x400'])
    # Housing centre is midway between the two mono cameras on M04.
    offset = np.asarray(settings['housing_offset']) + [0, .0375, 0]
    return settings['geometry_id'], k, offset


def projection_inputs(path, pose_dir, calibration):
    report = json.loads((pose_dir / 'report.json').read_text())
    if Path(report['source']).name != path.name:
        raise ValueError('Pose replay was built from a different recording')
    oak = lookup_config(str(path))['robot']['modules']['oak']['init']
    if oak.get('color_depth_alignment'):
        raise ValueError('RGB-aligned depth is unsupported')
    geometry_id, k, offset = projection_geometry(calibration)
    with LogReaderEx(str(pose_dir / 'pose.log'), ['pose.pose[pose3d,pose_quality,data_time_us]']) as log:
        poses = Trajectory((pose for _, _, pose in log), geometry_id)
    return poses, k, offset


def accumulate(path, pose_dir, calibration, start, duration):
    poses, k, offset = projection_inputs(path, pose_dir, calibration)
    points, times, origins, rotations = [], [], [], []
    skipped = 0
    segment = None
    with LogReaderEx(str(path), ['oak.depth_frame[depth,depth_capture_time_us]']) as log:
        for _, _, frame in log:
            t = frame['depth_capture_time_us']
            if t < start * 1e6:
                continue
            if t >= (start + duration) * 1e6:
                break
            sample = poses.at(t)
            if sample is None:
                skipped += 1
                continue
            index, position, orientation = sample
            if segment is not None and index != segment:
                raise ValueError(f'Pose discontinuity near {t / 1e6:.3f} s. Select a shorter window')
            segment = index
            xyz = project(frame['depth'], k, offset, position, orientation)
            points.append(xyz.astype(np.float32))
            times.append(t)
            rotations.append(quat.rotation_matrix(orientation))
            origins.append(position + quat.rotate_vector(offset.tolist(), orientation))
    if not any(map(len, points)):
        raise ValueError('No valid depth with synchronized poses in this window')
    print(f'{len(points)} frames, {skipped} without pose, segment {segment}')
    return points, np.asarray(times), np.asarray(origins), np.asarray(rotations)


def alignment(points, origins, rotations):
    """Compare first and last near-field surfaces in both directions."""
    from scipy.spatial import cKDTree

    def visible(x):
        return ((x[:, 0] > .3) & (x[:, 0] < 1.5) & (abs(x[:, 1]) < .75 * x[:, 0])
                & (abs(x[:, 2]) < .45 * x[:, 0]))

    world, camera = [], []
    for i in (0, -1):
        p = points[i]
        local = (p - origins[i]) @ rotations[i]
        keep = (p[:, 2] > -.05) & (local[:, 0] < 1.5)
        world.append(p[keep])
        camera.append(local[keep])
    if not all(map(len, world)):
        return None
    distances = []
    for clouds in (camera, world):
        both = []
        for i, j in ((0, 1), (1, 0)):
            k = (0, -1)[j]
            common = visible((world[i] - origins[k]) @ rotations[k])
            both.extend(cKDTree(clouds[j]).query(clouds[i][common])[0])
        if not both:
            return None
        distances.append(np.median(both) * 1000)
    return len(both), *distances


def render(path, xyz, times, origins):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 1, figsize=(10, 8), layout='constrained')
    for ax, i, label in zip(axes, (1, 2), ('Left Y (m)', 'Up Z (m)')):
        if i == 1:
            mask = xyz[:, 2] > -.05  # Hide the nominal floor in plan view.
        else:
            mask = np.ones(len(xyz), dtype=bool)
            ax.axhline(-.13, color='gray', ls='--', lw=1)
        # Interleave frames to keep the last observation from covering all others.
        idx = np.random.default_rng(0).permutation(np.flatnonzero(mask))
        cloud = ax.scatter(xyz[idx, 0], xyz[idx, i], c=times[idx] / 1e6, s=.3,
                           cmap='viridis', vmin=times.min()/1e6, vmax=times.max()/1e6)
        ax.plot(origins[:, 0], origins[:, i], color='crimson', marker='.', ms=3, label='Left camera')
        ax.set(xlabel='Forward X (m)', ylabel=label, aspect='equal')
        ax.grid(alpha=.2)
    axes[0].legend()
    fig.colorbar(cloud, ax=axes, label='Capture time (s)')
    fig.suptitle(path.stem)
    fig.savefig(path, dpi=140)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path)
    parser.add_argument('--poses', required=True, type=Path, help='Directory produced by dh2.pose_replay')
    parser.add_argument('--calibration', required=True, type=Path)
    parser.add_argument('--start', type=float, required=True, help='Seconds since recording start')
    parser.add_argument('--duration', type=float, default=3.)
    parser.add_argument('--output', type=Path, required=True, help='Output file stem')
    args = parser.parse_args()
    if not (0 <= args.start < np.inf and 0 < args.duration < np.inf):
        parser.error('Expected a nonnegative start and positive finite duration')
    points, times, origins, rotations = accumulate(args.log, args.poses, args.calibration, args.start, args.duration)
    args.output.parent.mkdir(exist_ok=True, parents=True)
    comparison = alignment(points, origins, rotations) if len(points) > 1 else None
    if comparison:
        count, before, after = comparison
        print(f'First/last near-field median distance ({count} queries): {before:.1f} -> {after:.1f} mm')
    xyz = np.concatenate(points)
    counts = [len(p) for p in points]
    np.savez_compressed(str(args.output) + '.npz', xyz=xyz, capture_us=times,
                        point_counts=counts, camera_xyz=origins, camera_body_rotation=rotations)
    render(Path(str(args.output) + '.png'), xyz, np.repeat(times, counts), origins)


if __name__ == '__main__':
    main()

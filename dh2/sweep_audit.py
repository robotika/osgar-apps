"""Compare frozen map predictions with subsequent recorded pose estimates."""
import argparse
import csv
import json
import math
from bisect import bisect_right
from pathlib import Path

import numpy as np
from osgar.lib import quaternion as quat
from osgar.lib.serialize import deserialize
from osgar.logger import LogReader, lookup_stream_names

from dh2.rolling_map import trajectory
from dh2.scene_check import pose_at
from dh2.sweep import footprint, path_samples


def audit(log, maps, pose_dir):
    directory = maps / log.stem
    report = json.loads((directory / 'sweep.json').read_text())
    dims, margin = report['dimensions_m'], report['margin_m']
    poses, segments = trajectory(pose_dir / log.stem / 'pose.log')
    times = poses[0]
    names = lookup_stream_names(str(log))
    wanted = ('app.desired_steering', 'platform.joint_angle', 'platform.bumpers_front')
    streams = {names.index(n) + 1: [] for n in wanted}
    with LogReader(str(log), only_stream_id=list(streams)) as reader:
        for t, sid, raw in reader:
            streams[sid].append((t.total_seconds(), deserialize(raw)))
    commands, angles, bumpers = streams.values()
    with np.load(directory / 'map.npz') as data:
        arrays = dict(data)
    for row in report['snapshots']:
        if row['event'] != 'periodic' or row['speed_mm_s'] <= 0:
            continue
        t = row['time']
        i = int(np.searchsorted(arrays['time'], t))
        if i == len(arrays['time']) or arrays['time'][i] != t:
            raise ValueError('Sweep and map timestamps disagree')
        end = next((s for s, (speed, _) in commands if s > t and speed <= 0), times[-1])
        segment = arrays['segment'][i]
        y, x = np.where(arrays['count'][i] >= 2)
        points = (np.column_stack((x, y)) + arrays['origin'][i] + .5) * arrays['resolution']
        start = arrays['joint'][i, :2]
        path = path_samples(start, quat.heading(arrays['orientation'][i]), math.radians(row['joint_deg']),
                            math.radians(row['target_deg']), .5)
        seen = np.zeros(len(points), bool)
        predicted = seen.copy()
        for xy, heading, joint, phase, _ in path:
            mask = footprint(points, xy, heading, joint, dims, margin)
            if phase == 'roll':
                predicted |= mask & ~seen
            seen |= mask
        if predicted.sum() != row['roll']:
            raise ValueError('Rebuild sweep results for this map')
        samples = times[(times > t) & (times < end)]
        reached = np.zeros(len(points), bool)
        inner = reached.copy()
        # Diagnostic only. Trim one grid cell from each side, retaining both bumper lengths.
        narrow = (*dims[:2], dims[2] - 2 * arrays['resolution'])
        travel = 0.
        previous = start
        until = t
        for s in [*samples, end]:
            j = np.searchsorted(times, s)
            if j >= len(times) or segments[j] != segment:
                break
            pose = pose_at(s, poses)
            if pose is None:
                break
            a = bisect_right(angles, s, key=lambda item: item[0])
            if not a:
                break
            angle = angles[a - 1][1][0]
            joint = math.radians(angle / 100)
            xy = pose[0][:2]
            travel += np.linalg.norm(xy - previous)
            previous = xy
            until = s
            heading = quat.heading(pose[1]) - joint / 2
            reached |= footprint(points, xy, heading, joint, dims, margin)
            inner |= footprint(points, xy, heading, joint, narrow, margin)
        matched = reached & predicted
        support = arrays['count'][i, y[matched], x[matched]]
        ages = t - arrays['last'][i, y[matched], x[matched]]
        yield dict(log=log.stem, time=t, stop=end, truncated=bool(until < end),
                   contact=any(v and t < s <= end for s, v in bumpers),
                   next_contact=next((s for s, v in bumpers if v and s > t), None),
                   joint_travel_m=round(travel, 3), first_roll_m=row['first_roll_m'],
                   predicted=row['roll'], entered=int(matched.sum()),
                   entered_inner=int((inner & matched).sum()),
                   max_support=int(support.max()) if len(support) else None,
                   youngest_s=round(float(ages.min()), 3) if len(ages) else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for name in ['maps', 'pose-dir', 'output']:
        parser.add_argument('--' + name, required=True, type=Path)
    args = parser.parse_args()
    rows = [r for log in args.logs for r in audit(log, args.maps, args.pose_dir)]
    if not rows:
        parser.error('No forward periodic snapshots')
    with args.output.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()

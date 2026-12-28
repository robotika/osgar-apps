"""Offline articulated footprint checks against saved DH2 rolling maps."""
import argparse
import json
import math
from bisect import bisect_right
from pathlib import Path

import numpy as np
from osgar.lib import quaternion as quat
from osgar.lib.serialize import deserialize
from osgar.logger import LogReader, lookup_stream_names


def path_samples(xy, yaw, joint, target, distance, axle=.16):
    """Symmetric no-slip axles. Articulate at rest, then roll at fixed articulation."""
    xy = np.array(xy, dtype=float)
    heading = yaw - joint / 2
    yield xy, heading, joint, 'initial', 0.
    steps = math.ceil(abs(target - joint) / math.radians(2))
    for angle in np.linspace(joint, target, steps + 1)[1:]:
        lateral = -axle * (angle - joint) / (2 * math.cos((angle + joint) / 4))
        xy = xy + lateral * np.array([-math.sin(heading), math.cos(heading)])
        joint = angle
        yield xy, heading, joint, 'steer', 0.
    steps = math.ceil(abs(distance) / .02)
    if steps:
        ds = distance / steps
        turn = ds * math.tan(joint / 2) / axle
        for i in range(steps):
            mid = heading + turn / 2
            xy = xy + ds / math.cos(joint / 2) * np.array([math.cos(mid), math.sin(mid)])
            heading += turn
            yield xy, heading, joint, 'roll', (i + 1) * ds


def footprint(points, xy, heading, joint, dimensions, margin):
    front, rear, width = dimensions
    result = np.zeros(len(points), dtype=bool)
    for sign, extent in [(1, front), (-1, rear)]:
        angle = heading + sign * joint / 2
        c, s = math.cos(angle), math.sin(angle)
        longitudinal, lateral = ((points - xy) @ np.array([[c, -s], [s, c]])).T
        result |= ((sign * longitudinal >= -margin) & (sign * longitudinal <= extent + margin)
                   & (abs(lateral) <= width / 2 + margin))
    return result


def sweep(points, path, dimensions, margin):
    seen = np.zeros(len(points), dtype=bool)
    counts = dict(initial=0, steer=0, roll=0, first_roll_m=None)
    for xy, heading, joint, phase, distance in path:
        new = footprint(points, xy, heading, joint, dimensions, margin) & ~seen
        if new.any():
            counts[phase] += int(new.sum())
            if phase == 'roll' and counts['first_roll_m'] is None:
                counts['first_roll_m'] = distance
            seen |= new
    return counts


def analyze(log, directory, dimensions, margin):
    names = lookup_stream_names(str(log))
    streams = {names.index(n) + 1: [] for n in ('platform.joint_angle', 'app.desired_steering')}
    with LogReader(str(log), only_stream_id=list(streams)) as reader:
        for t, sid, raw in reader:
            streams[sid].append((t.total_seconds(), deserialize(raw)))
    angles, commands = streams.values()
    with np.load(directory / 'map.npz') as data:
        arrays = dict(data)
    rows = []
    resolution = float(arrays['resolution'])
    for i, t in enumerate(arrays['time']):
        a = bisect_right(angles, t, key=lambda item: item[0])
        b = bisect_right(commands, t, key=lambda item: item[0])
        if not a or not b:
            continue
        joint = angles[a - 1][1][0] / 100
        speed, target = commands[b - 1][1]
        distance = .5 if speed > 0 else -.3 if speed < 0 else 0
        y, x = np.where(arrays['count'][i] >= 2)
        points = (np.column_stack((x, y)) + arrays['origin'][i] + .5) * resolution
        path = path_samples(arrays['joint'][i, :2], quat.heading(arrays['orientation'][i]),
                            math.radians(joint), math.radians(target / 100), distance)
        rows.append(dict(time=float(t), event=str(arrays['event'][i]), speed_mm_s=speed,
                         joint_deg=joint, target_deg=target / 100,
                         **sweep(points, path, dimensions, margin)))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', type=Path, nargs='+')
    parser.add_argument('--maps', type=Path, required=True)
    parser.add_argument('--dimensions', nargs=3, type=float, metavar=('FRONT', 'REAR', 'WIDTH'),
                        help='Joint to front and rear faces, and full width in metres')
    parser.add_argument('--margin', type=float, default=0.)
    args = parser.parse_args()
    # Joint to each bumper and overall width across the outside wheel edges.
    dimensions = args.dimensions or [.28, .28, .38]
    if min(dimensions) <= 0 or args.margin < 0 or not np.isfinite([*dimensions, args.margin]).all():
        parser.error('Expected positive finite dimensions and a nonnegative finite margin')
    for log in args.logs:
        directory = args.maps / log.stem
        rows = analyze(log, directory, dimensions, args.margin)
        report = dict(source=str(log), dimensions_m=dimensions,
                      dimension_source='measured' if args.dimensions is None else 'override',
                      margin_m=args.margin, usable_for_driving=False, snapshots=rows)
        (directory / 'sweep.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        print(log.name, len(rows), 'snapshots')
        for row in rows:
            if row['event'] == 'front_contact':
                print(row)


if __name__ == '__main__':
    main()

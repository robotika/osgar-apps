# Offline depth projection

Use a recording with left-aligned 640×400 OAK depth and a matching
[pose replay](pose-replay.md). Rebuilding the poses applies the current
Matty model even to runs recorded before the rear yaw change.

```bash
log=/data/matty/m04-matty-go-cam-261229_105815.log
cal=matty/calibration/m04-oak-calibration.json
uv run --locked python -m dh2.pose_replay "$log" --calibration "$cal" --output /tmp/poses
uv run --locked python -m dh2.depth_projection "$log" \
  --poses /tmp/poses/m04-matty-go-cam-261229_105815 --calibration "$cal" \
  --start 5.2 --duration 3 --output /tmp/threshold
```

Open `/tmp/threshold.png` for plan and side views coloured by capture
time. The plan hides points below 8 cm above the nominal floor.
The NPZ stores all sampled world XYZ in metres, grouped by frame.
Split `xyz` at `np.cumsum(point_counts)[:-1]`. Each frame has a
`capture_us`, left camera centre `camera_xyz` and body-to-world
rotation matrix `camera_body_rotation`.

The tool pairs each depth capture with source times in the pose bundle.
It interpolates joint position linearly and front attitude by SLERP before
rotating the camera offset. It skips unbracketed frames and refuses to
combine segments across rejected intervals or gaps longer than 300 ms.
After a break the earlier travel is uncertain. Use relative geometry
within a segment only.

Depth is axial millimetres. Sample every fourth row and column from
0.3 to 3 m. M04's SDK frame intrinsics matched the factory left intrinsics
at this resolution. Rectified optical right/down/forward maps to body
−Y/−Z/+X. The nominal left lens lies 37.5 mm left of the housing centre
on M04. Check the mount, baseline and frame metadata before using another
camera. The pose calibration digest checks consistency with the replay,
but cannot identify the physical camera. Joint height is fixed in the model.

## M04 comparison

Each three-second window contained 30 synchronized frames. For 114656
use `--legacy-imu` when generating the pose log. Its clock alignment is
approximate. The front bumper activated at 63.478 s.

| Run | Start (s) | First/last queries | Camera frame median (mm) | World frame median (mm) |
| --- | ---: | ---: | ---: | ---: |
| 114656 bookshelf | 60.5 | 2099 | 127.3 | 32.5 |
| 105815 threshold | 5.2 | 822 | 243.7 | 24.5 |
| 104057 stationary +30° | 3.8 | 87 | 632.8 | 685.4 |
| 104136 stationary −30° | 3.8 | 346 | 611.7 | 598.3 |

Compare nearest neighbours in both directions between the first and last
frame. Use points above Z = −0.05 m within 1.5 m axial depth. Query only
points projecting inside the other camera's approximate field of view at
0.3–1.5 m. Use identical queries for both coordinate systems. This measures
surface overlap. Occlusions, changing depth coverage and repeated surfaces
can dominate the result. The stationary turns have sparse near-field
coverage and poor agreement in both frames. Repeat with a textured corner
visible throughout the turn before judging rotational accuracy.

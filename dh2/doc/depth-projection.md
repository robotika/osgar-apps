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

## M04 bookshelf, 30 December 2026

All six recordings passed strict app and pose replay. Both IR settings
were zero. Run 103642 had `app.dist=0` and only issued the final zero
command. For articulation use zero speed and leave distance nonzero.

The five longer recordings started with the same sparse depth array,
repeated for 8–9 frames despite distinct capture times. Only about 0.7%
of sampled pixels were in the 0.3–3 m band. The steering commands began
around +3.8 s, before useful depth appeared around +4.4 to +4.6 s.
An early frame can therefore spoil a first/last comparison.

For a separate check, assume the joint started in the same position and
heading for the three zero-speed runs. Use the last projected frame before
+7.5 s in 103542 as reference. Compare it separately to each of the last
five frames before +7.5 s in each turn and take the median of those five
alignment results. No point cloud registration was applied.

| Run | Front yaw at end of window | Camera frame | World frame |
| --- | ---: | ---: | ---: |
| 103755 (+30° joint) | +15.1° | 123 mm | 12 mm |
| 103824 (−30° joint) | −15.0° | 105 mm | 12 mm |

The positive turn had two encoder faults after +9 s, outside this window.
The comparison supports the settled rotational transform. It does not
test synchronization through the fast part of the turn.

For 103913 and 103935 platform displacement was +505 and −506 mm along X.
The forward run started facing books at about 716 mm. A 500 mm approach
brings that surface inside the observed near limit of about 317 mm.
Only 15% of the final forward frame had nonzero depth. On reversing,
the median nearest-neighbour distance improved from 164 to 15 mm over
+5.1 s to the end. Median nonzero depth in the central 60×60 pixels
reached 654 mm in the last reverse frame and was still increasing.
There is no settled endpoint measurement to verify return accuracy.

## M04 bookshelf with a two-second initial pause

On 30 December, 105446 stopped at startup. STOP arrived at +0.103547 s
and the only command was zero at +0.103919 s. There were no poses.
All three logs passed strict app and pose replay. Neither drive reported
bumper contact or lost pose continuity. Both IR settings were zero.

| Run | First pose publication to command | Platform X | Joint X | Depth coverage before command |
| --- | ---: | ---: | ---: | ---: |
| 105508 forward | 2.133 s | +514 mm | +500.5 mm | 45% |
| 105533 reverse | 2.085 s | −511 mm | −497.7 mm | 64% |

Coverage is the fraction of all pixels between 0.3 and 3 m in the last
frame captured before the command. During the final five pre-command
frames it increased from 39% to 45% forward and held near 65% in reverse.
The pause provided useful reference frames in both runs.

Rebuild the poses and project from +5 s for 5 s. Compare each of the
last five pre-command frames to each of the last five projected frames.
Across these 25 pairs the median of the near-field alignment distances
fell from 403 to 109 mm forward and from 408 to 42 mm in reverse.
The forward reference was sparser and less stable. The logs end near
the stop commands, so the similar magnitudes of estimated travel cannot
establish the physical return error.

## Longer approaches and terrain, 30 December 2026

Both M04 logs passed strict app and pose replay. Each commanded 0.15 m/s
straight ahead. Neither lost translation continuity. The encoder timing
fallback recovered one interval per run. Times below measure the delay
between the logged front bumper and the zero command, excluding braking.

| Run | Final joint XY (m) | Front bumper (s) | Command delay (ms) |
| --- | ---: | ---: | ---: |
| 110219 | 2.040, 0.009 | 20.076 | 0.29 |
| 112002 | 5.198, 0.064 | 41.453 | 1.08 |

![Section tilt and loss of depth returns before bumper contact](terrain-contact.png)

In 112002 roll relative to the pre-drive median first exceeded 8° at
31.91 s in front and 34.32 s at the rear, separated by 0.36 m of estimated
forward travel. The largest difference in roll changes was 15.2°.
Mean wheel constraint RMS increased from 0.33 mm at 16–31 s to 1.25 mm
at 31–40 s. Median world-frame surface disagreement over those windows
was 18.6 and 19.4 mm respectively, comparing frames ten samples apart
with at least 100 queries. Overlapping surfaces can agree locally even
when the planar model misses changes in joint elevation.

For a retrospective visibility check, transform earlier points into the
last published front pose. Count points 22–34 cm forward of the joint,
within 18 cm of the centreline and between −5 and +27 cm vertically.
This region surrounds the nominal bumper. It cannot identify the precise
contact point. The last frame with at least ten such samples was at
18.213 s in 110219 (1.86 s before contact, about 26 cm remaining) and
39.917 s in 112002 (1.54 s, about 21 cm remaining). Returns clustered on
the right in 110219 and on the left in 112002. At 39.72 s the median
lateral position was 15.3 cm left. Use both runs to test whether a local
map retains off-centre obstacles through the close-range blind spot.

# Rolling depth map

The offline tool builds a local map from [replayed Matty poses](pose-replay.md)
and OAK depth. It sends no commands. Run from the repository root.

```bash
cal=matty/calibration/m04-oak-calibration.json
for run in 110219 112002; do
    name=m04-matty-go-cam-261230_$run
    log=/data/matty/$name.log
    uv run --locked python -m dh2.pose_replay "$log" --calibration "$cal" --output /tmp/poses
    uv run --locked python -m dh2.rolling_map "$log" --poses "/tmp/poses/$name" \
        --calibration "$cal" --period 0.5 --output "/tmp/maps/$run"
done
```

Open the last PNG to inspect the final snapshot. The arrow shows the front
section heading from the joint. The red box spans 22–34 cm forward and
18 cm to either side. Grey means unknown. The two panels have different
scales. The full map covers 6 × 6 m.

## What survives a turn or a stop

The 120 × 120 grid translates in whole 5 cm cells with the central joint.
Axes stay fixed in odometry. Leaving the window evicts a cell. Pose
discontinuities reset the grid. A scan, a long pause or a missing depth
return leaves prior obstacle evidence intact.

Use the [capture-time projection](depth-projection.md) within 1.5 m of the
joint. Elevation is the minimum height in the latest frame observing a cell,
relative to the assumed floor 13 cm below the joint. Separately, eight or
more sampled points 8–45 cm above that floor in one cell give one vote.
Five distinct captures confirm a candidate. These experimental thresholds
reduced isolated hits in the two test logs. They can miss small obstacles.
No clearing of moving objects, free-space inference or drop detection is
implemented. Pose Z is fixed, so uneven ground can look like an obstacle.

## Snapshot format

`map.npz` contains scalar `resolution` in metres and arrays indexed by
snapshot. Periodic snapshots use depth capture time. A front bumper rising
edge adds a snapshot of existing evidence using the latest preceding pose
within 300 ms. It contributes no votes. Offline pose interpolation can use
an IMU sample delivered after capture.

- `time_us`, `pose_us`, `segment`, `contact` give recording times, continuous
  pose segment and event flag.
- `position` and `orientation` are joint XYZ in metres and front XYZW.
- `origin` is the lower-left cell index in odometry. For a grid entry
  `[row, col]`, world XY is `(origin + [col, row] + 0.5) * resolution`.
- `elevation` is in metres with NaN for unseen cells. `hits` counts supporting
  frames. `last_us` gives the last supporting capture or −1 for no votes.

## December 30 contact checks

| Run | Snapshots | Confirmed cells in box at contact | Last supporting depth before contact |
| --- | ---: | --- | --- |
| 110219 | 34 | 10 on right | 1.86–2.56 s |
| 112002 | 77 | 4 on left | 1.34–2.44 s |

![Right side contact](rolling-map-110219.png)

![Left side contact after uneven terrain](rolling-map-112002.png)

Using the final box retrospectively, the first snapshots with at least two
confirmed cells in it were at +13.81 and +37.72 s, with about 91 and 53 cm
of estimated forward travel remaining. A live controller would have to
predict the path. Contact itself gives no exact obstacle position.

In 112002 the moving box also contained six confirmed cells at +31.72 s
where Matty continued across the terrain. A rule that stops at every
confirmed cell would interrupt this run early. Evaluate terrain and
false stops before connecting the map to motion control.

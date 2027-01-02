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

## M03 in low light, 30 December 2026

All three go-cam recordings passed strict app and pose replay. The
[M03 factory export](../../matty/calibration/m03-oak-calibration.json)
matches the recorded geometry digest. Both metadata captures confirmed
left alignment and the same intrinsics in all 40 frames. The chassis
offsets still assume the M04 mounting geometry.

The following results use the original estimator at `69a52eb`.
Both IR settings were zero. Coverage below is the median fraction of
all depth pixels between 0.3 and 3 m after +5.7 s. Distances are final
estimated forward coordinates.

| Run | Platform X | Joint X | Coverage | End |
| --- | ---: | ---: | ---: | --- |
| 162458 | 1.028 m | 0.947 m | 35.5% | Front bumper |
| 162623 | 5.013 m | 4.954 m | 17.1% | Distance |
| 162731 | 1.022 m | 1.014 m | 31.4% | Front bumper |

Both contact boxes were empty of confirmed evidence at the bumper event.

- In 162458, two confirmed cells fell inside the final box retrospectively
  at +11.2 s. Encoder and power flags interrupted translation and reset
  the map repeatedly, including an encoder fault at +13.59 s just before
  contact. Comparing positions across these breaks is approximate.
- In 162623, two ESP32 power flags at +8.14 and +33.41 s split the map.
  The low voltage bit was clear.
- In 162731, translation stayed continuous. Four cells in the box had
  support counts of 2, 2, 1 and 1, below the five-frame threshold.
  Front pitch started near −4.9° with the same horizontal camera mount
  used in all three runs.

These runs are counterexamples to generalizing the M04 contact results.

All seven raw ESP32 packets with `ERROR_POWER` (five in 162458 and two
in 162623) reported current as 65535 and voltage between 11.000 and
11.268 V. Matty firmware sets current to −1 when the servo current
read fails and transmits it as an unsigned 16-bit value. Six events
occurred while driving. The original estimator rejected both adjacent
wheel intervals even when the encoder error bit was clear.

### Replay with current read failures treated as diagnostics

Rebuild the M03 pose logs before regenerating the maps. For each run,
compare the final joint X and the number of continuous pose segments.
The estimator starts a new segment at each rejected interval.

| Run | Joint X before → after | Segments before → after |
| --- | ---: | ---: |
| 162458 | 0.947 → 1.061 m | 19 → 11 |
| 162623 | 4.954 → 5.014 m | 5 → 1 |
| 162731 | 1.014 → 1.014 m | 1 → 1 |

The 5 m run retained its map throughout, including the closely spaced
reports at +8.138 s. Encoder errors still interrupted 162458. Both
bumper boxes remained empty of confirmed cells at contact. Recovered
wheel travel does not establish physical distance or eliminate slip.

## Experimental terrain comparison

Run the same command with `--follow-tilt` and a separate output directory.
The default keeps the horizontal reference. The NPZ scalar `follow_tilt`
records which reference was used.

In tilt mode the assumed ground plane is parallel to the front section
and 13 cm below the joint along the section's down axis. Measure each
point's perpendicular height at depth capture time. Both elevation and
obstacle voting use this height. Grid XY stays in odometry coordinates.
This models a continuous slope under all visible points. It cannot
estimate changes of grade ahead, joint elevation or wheel slip. Heights
from successive views can therefore disagree at a crest or a step.

For the [M03 outdoor runs](m03-outdoor.md), the table counts 0.5 s
snapshots with at least one confirmed cell in the front bumper box.

| Run | Horizontal | Follow tilt |
| --- | ---: | ---: |
| 145505 flat reference | 4/74 | 4/74 |
| 144948 climb | 47/75 | 24/75 |
| 150120 climb | 55/74 | 14/74 |
| 145611 bridge | 35/74 | 36/74 |
| 145305 descent | 1/73 | 13/73 |
| 145215 descent ending in STOP | 1/68 | 29/68 |

Across the eleven runs that reached their odometry targets, counts fell
from 256 to 143 of 816 snapshots. The operator observed wheels spinning
without traction on several runs. Slip can inflate estimated travel and
misplace stored obstacles relative to the bumper. The affected intervals
are unknown, so these counts cannot establish a false-positive rate.

Of eleven outdoor bumper events, nine had evidence with the horizontal
reference and ten with tilt. Tilt added 144836 and still missed 150008.
Both M04 indoor contacts retained evidence (10 and 20 cells with tilt).

Use the horizontal default as a control. The bridge and descents need
a better estimate of the ground ahead before considering motion control.

## Depth-based ground estimate

Pass `--estimate-ground` in place of `--follow-tilt` and use a separate
output directory. Both modes use the front attitude at capture time.
The depth fit estimates an additional longitudinal slope ahead of the
robot. Cross-slope follows the front roll. This is a geometric reference
for obstacle heights. Traversability also depends on traction, clearance,
grade limits and the path of all four wheels.

In front coordinates the plane passes through the nominal ground under
the front axle at X = 0.16 m, Z = −0.13 m. For each frame independently:

1. Take nearby samples at least 70 cm ahead of the joint, within 45 cm
   of the centreline and less than 8 cm from the tilted nominal floor.
2. Compute rise over run from the anchor. Keep grades within 0.05 of
   their median. Require 24 supporting points spanning at least 20 cm
   both forward and sideways.
3. Limit the median supporting grade to ±0.10 (10% relative to the body).
   Use perpendicular distance to that plane for elevation and voting.
   Without support, use the uncorrected tilt model for this capture.

The NPZ includes scalar `estimate_ground` and per-snapshot `ground_grade`,
the last fitted correction in m/m, NaN when unavailable. No fit is
carried across a sparse frame. Previously supported cells retain their
evidence. The model cannot separate a broad low step from a ramp in
every case. A crest, suspension motion or wheel slip can also leave
inconsistent evidence in the grid.

### Replay on the same recordings

| Run | Horizontal | Tilt | Depth fit |
| --- | ---: | ---: | ---: |
| 145505 flat reference | 4/74 | 4/74 | 4/74 |
| 144948 climb | 47/75 | 24/75 | 7/75 |
| 150120 climb | 55/74 | 14/74 | 5/74 |
| 145611 bridge | 35/74 | 36/74 | 36/74 |
| 145305 descent | 1/73 | 13/73 | 6/73 |
| 145215 descent ending in STOP | 1/68 | 29/68 | 18/68 |
| All 11 distance completions | 256/816 | 143/816 | 109/816 |

The table counts snapshots with confirmed evidence in the bumper box.
For outdoor front bumper events, evidence at contact was present in
9/11, 10/11 and 11/11 cases respectively. Runs 145357, 145819 and
150008 each had just one confirmed cell with the fit. Both indoor checks
retained evidence (8 cells in 110219 and 20 in 112002).

These logs were used to select the fit limits. A wider ±16 cm candidate
band with a ±0.15 grade limit lost the 145819 contact. Validation on new
runs is needed. A hit at contact does not demonstrate advance warning or
identify the object. The bridge remains a useful failure case.

### Bridge entrance and open grid (145611)

The colour video shows a transverse wooden log at the entrance. It leaves
the bottom of the image by about +14 s. Its subsequent motion is unknown.
The front section pitches sharply around +19 s. Treat the entrance as a
possible physical obstacle, separate from the later crossing.

From +31 s to the end, all 19 half-second snapshots had confirmed cells
in the bumper box. To check for stale entrance evidence, collect the
union of these confirmed cell locations in odometry coordinates. For
each depth frame after +31 s, count one observation per location with at
least eight obstacle-height samples in that frame. Across 1,287 such
observations the median within-cell axial depth was 0.402 m (10th–90th
percentiles 0.331–0.498 m). Median apparent height was 0.154 m.

This is continuing near-field evidence. For comparison, a horizontal deck
0.29 m below a level camera would first enter the bottom row at about
0.56 m axial depth with M03 intrinsics. Repeated grid bars can give
ambiguous stereo matches, and the openings expose surfaces below the
deck. The recording cannot confirm individual disparities. Keep this
run as a stereo reliability test separate from ordinary slope tests.

## Live recording

The [Matty camera test](../../matty/README.md#record-a-matty-test) runs
`dh2.map_node:MapNode` in parallel with the drive app. Start with the
zero-propulsion command there. The app ignores the map. This configuration
uses left-aligned 640 × 400 depth and enables experimental ground estimation.
Setting `mapping.estimate_ground=False` selects the level plane.

The node uses capture time and waits for an exact or bracketing front pose.
It keeps 32 poses and at most 10 pending images. It skips stale or duplicate
captures and never interpolates across pose interruptions. Each new segment
starts with an empty map. The first synchronized frame and the first frame
at or after each subsequent interval publish `mapping.snapshot`.
Set `mapping.period` in seconds (default 0.5). No new synchronized depth
means no publication. Extra bumper snapshots remain an offline feature.

The bundle holds metadata (capture time in µs, segment, cell resolution in
metres, lower-left origin in grid cells, interpolated front pose and optional
grade) and three compressed arrays indexed by row Y and column X.
`elevation_mm` uses −32768 for unknown cells. `hits` counts supporting frames
and `last_us` gives the last supporting capture time, or −1 for no evidence.

Check strict replay and render the last logged snapshot with the plotting
dependencies installed. Set `log` to a new recording containing the node.

```bash
uv run --locked python -m osgar.replay "$log" --module mapping
uv run --locked python - "$log" <<'PY'
import sys
from osgar.logger import LogReaderEx
from dh2.map_node import unpack_snapshot
from dh2.rolling_map import render

last = None
with LogReaderEx(sys.argv[1], ['mapping.snapshot']) as reader:
    for _, _, last in reader:
        pass
if last is None:
    raise SystemExit('No synchronized snapshots')
render('last-map.png', unpack_snapshot(last))
PY
```

## M03 night runs, 2027-01-01

Strict replay of mapping passed for all four logs. The map was passive.
Here a positive means a periodic snapshot with at least one confirmed
cell in the bumper box. Only the clear drive is a moving negative control.

| Run | Scene | Recorded positives | Offline 8–15 cm band |
| --- | --- | ---: | ---: |
| 172423 | Stationary indoors | 0/53 | 0/53 |
| 172942 | Clear 5 m drive | 61/73 | 0/73 |
| 172855 | House corner, no bumper signal | 38/47 | 16/47 |
| 173049 | Low obstacle, front bumper at 18.014 s | 18/29 | 4/29 |

For 172942, trace each confirmed bumper cell back to the captures that
voted for it, up to its last appearance in the box. Count each cell and
capture pair once. Across 276 distinct cells and 2,234 votes, the median
of per-vote median axial depths was 0.685 m. Apparent height above the
estimated ground was 0.227 m (10th–90th percentiles 0.188–0.395 m).
Across confirmed cell appearances the median age of the last vote was
3.50 s. The map carries earlier apparent obstacles into the blind area.

At +8 and +16 s the left image shows a clear path with a strong projected
dot pattern. Depth shows broken patches at short range near the image
centre. Repeated stereo mismatches are plausible. The recordings do not
isolate the effect of the projector. A useful control would repeat the same
clear route with the flood unchanged and only the projector disabled.

For the offline comparison, replay the same poses and depth, changing
only the upper bound in RollingMap.observe's candidate mask from .45 to
.15 m. Apply the mask before counting eight points per cell per capture.
Keep five captures, the original ground fit and the original snapshot times.
Narrowing the band can only remove votes. On the clear run, upper bounds
of 12, 15 and 18 cm all gave zero positives, while 20 cm gave 30/73.

At 15 cm the corner had three confirmed cells at +17.33 s, just before
the load increased. The low obstacle had seven at +17.84 s, only about
0.17 s before bumper activation. Both runs also had isolated early hits.
On the daytime bridge (261231_145611), 33/74 snapshots still had evidence
with the narrower band, compared with 36/74 originally.

Keep the full height range for review. A separate count of cells with
low support could help distinguish these cases. A hard upper cutoff can
hide obstacles with an unseen base. The bumper box measures retained
evidence too late to establish a safe stopping distance.

### Checking the recorded stereo pairs

All 752 left/right/depth triplets in the three moving runs paired by
sequence number. The largest capture timestamp spread was 21 µs. The
mono streams branch off before stereo processing, so rectify the decoded
images first. H.265 can blur dots and edges. Compression of the saved
video cannot cause errors in the separately computed onboard depth.

For a spot check, rectify both 640 × 400 grayscale views with OpenCV,
using M03 EEPROM intrinsics scaled by half, distortion coefficients and
rectification rotations, with queried left intrinsics as the common output
matrix. Compare 21 × 21 patches using TM_CCOEFF_NORMED over disparities
0–95 px and vertical offsets ±2 px. Sample every fourth pixel from each
region's upper left, keeping logged depths strictly between 350 and 850 mm.
Count agreement when the best match is within 2 px of round(30100 / depth_mm).

| Run | Sequences | Region [x0,x1) × [y0,y1) | Agreement |
| --- | --- | --- | ---: |
| Clear path 172942 | 125–134 | [320,455) × [210,270) | 0/458 |
| Obstacle 173049 | 115–124 | [220,370) × [310,380) | 2931/3371 |

In sequence 125 the median disparity implied by onboard depth was 46 px,
versus 11 px from patch matching. In obstacle sequence 115 both medians
were 59 px. These are selected regions with overlapping patches and
approximate rectification. They support a stereo mismatch hypothesis,
but cannot establish ground truth or the cause of the mismatch.

## M05 forward stopping, 2027-01-02

Run IDs below expand to `m05-matty-go-cam-270102_<ID>.log`. Strict replay
passed for `mapping`, `pose` and `app` on all 18 recordings. The laser was
off throughout. Runs through 152357 used no IR flood. Later runs used
33% flood and recorded both mono cameras alongside RGB. The base config
now defaults to 33% flood. Use `--left` in the [viewer](../README.md#interactive-recording-viewer)
to inspect the mono image in low light.

The [optional forward stop](../../matty/README.md#experimental-forward-stop)
checks each synchronized depth capture. It requires three edge-connected
cells with repeated support 8–15 cm above estimated ground. The snapshot
`hits` array covers 8–45 cm. Replay the depth and pose inputs to inspect
the narrower band. A snapshot alone cannot explain every stop.

### Stationary checks

The clear floor (143901) and the box at 61 cm camera depth (143957)
produced no alert. The latter was about 54 cm beyond the bumper, outside
the 37 cm lookahead. With the box at 40 cm camera depth (151149), the
first positive report arrived at +4.76 s. The final 117 reports
starting with that one were true. These runs commanded zero speed.

### Approaches

All 13 active runs requested 3 m at 0.15 m/s. Distances below are forward
odometry at log end. A map stop means the app commanded zero on
`mapping.front_blocked`. The recordings do not measure final braking distance.

| Run | Distance (m) | Outcome |
| --- | ---: | --- |
| 151858, 151952 | 0.84, 0.62 | Indoor map stops |
| 152054 | 0.98 | Map stop before the crate |
| 152130, 152208, 152246 | 3.01 each | Completed |
| 152326 | 0.52 | Early stop on passable uphill grass |
| 152357 | 0 | Blocked before starting near the garden door |
| 154510 | 2.51 | Map stop |
| 154601, 154639 | 3.01 each | Completed |
| 154712 | 2.10 | Map stop |
| 154750 | 2.37 | Fence missed by map, front bumper stopped the run |

### Regression cases

**152326 — uphill grass.** At +9.45 s, 12 confirmed cells spanned the
corridor. Median apparent heights in the first and last supporting frames
were about 8.7 and 8.9 cm, just above the 8 cm threshold. Both frames used
the front-section plane because the grade fit was unavailable. Check changes
to ground estimation against this run and the real low obstacle in 152054.

**152357 — garden door at startup.** The first blockage report at +4.02 s
was true. Five captures supported three adjacent cells at 31.5 cm camera
depth and about 12 cm apparent height. All supporting samples came from
row 396, the last sampled row of the 400-row image. This suggests a stereo
border artefact. Excluding the bottom eight rows offline removed this alert
without changing the first alert times or completion outcomes of the other
seven active runs without flood. The log ends after eight depth frames,
so the experiment cannot establish what would happen during an approach.

The stationary repeats with flood produced no alerts in the dark room
(153636) or at the garden door (153736). At the door, valid depth in the
first eight frames rose from 14% to 49%. Camera placement and ambient light
were uncontrolled. The contribution of the flood alone remains uncertain.

**154750 — thin metal fence.** The bars are visible in the left image near
+20 s. At the end of the run the corridor contained eight confirmed cells
in the full height band and none in the low band. The map never reported
a blockage. The front bumper triggered at +22.092 s and the app commanded
zero at +22.093 s. Check any use of taller returns against the clear M03
night drive (172942), where the full band produced repeated false positives.

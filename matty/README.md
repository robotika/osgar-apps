# Passive Matty pose provider

`matty.pose3d:MattyPose3D` is a reusable shadow node. It publishes estimates and
quality information, with no motion commands. This first version has planar
joint translation and separate front/rear 3D attitudes; it is not full terrain
odometry and is not used by the DH2 controller yet.

## Record a Matty test

[matty-go-cam.json](config/matty-go-cam.json) replaces the former
Robotem rovně config. Run from the repository root. Check the robot's
`OSGAR_LOGS_PREFIX` before launch. With `use_robot_calibration` enabled,
`m04-` selects [M04's factory export](calibration/m04-oak-calibration.json)
for camera `14442C10116FDAD600`. Selection uses the prefix alone. Verify
the camera identity separately if swapping hardware. A missing prefix or
missing file prevents startup. For another robot, capture its own file
with `python -m dh2.capture_calibration --output matty/calibration/m05-oak-calibration.json`
(substitute its prefix), then verify the mounting and sensor axes.

**The default run drives forward.** For the first recording use zero
propulsion with the steering centred. Allow space for the joint to move.
The app ends on STOP or either bumper, including at startup.

```bash
uv run --locked python -m osgar.record matty/config/matty-go-cam.json \
  --duration 30 --params app.max_speed=0 app.steering_deg=0 app.timeout=30
```

The same run records a passive [rolling map](../dh2/doc/rolling-map.md#live-recording)
from depth and front poses. The app ignores `mapping.front_blocked` by default.

For stationary articulation change `app.steering_deg` to 30 or -30.
Keep `app.dist` nonzero even for steering in place. Zero distance skips the command.
The camera test waits two seconds after the first pose publication to
record a stationary depth reference. Set `app.initial_pause=0` to skip it.
The first `platform.pose2d` after the pause with platform status available
sets the displacement baseline and starts the motion timeout. Include
startup and pause time in the overall recording duration. On a clear path with room to stop, omit the
overrides for a 1 m forward test at 0.15 m/s. The Go motion timeout is
12 s. For 90 cm in reverse use `app.dist=-0.9 app.max_speed=0.15`.
Distance is estimated straight-line displacement, even in a turn.
The default run has no depth-based stopping.

The default uses 33% IR flood with the laser projector off. Use
`--params oak.flood_light_current=0` to disable the flood. Add
`oak.is_stereo_images=True` to the parameters to record both grayscale
cameras alongside RGB.

By default the OAK records H.265 color and left-aligned depth at 10 fps. At 100 Hz,
five IMU samples span about 40 ms compared with 90 ms for ten. Smaller
batches reduce waiting for a bracketing attitude without changing the
sample rate. Actual delivery depends on scheduling.

Replay a new recording with `uv run --locked python -m osgar.replay LOG --module pose`.
Use the same calibration file as the recording. The pose quality geometry
identifier includes a digest of its contents.

See the [M04 stationary and driving test results](doc/indoor-yaw.md) for the rear heading discrepancy during articulation.

## Experimental forward stop

M05 uses [camera 1844301091A3BD0800](calibration/m05-oak-calibration.json)
with `OSGAR_LOGS_PREFIX=m05-`. Verify the horizontal mount. Start with the
stationary command above. Compare a clear path with a box about 0.6 m
ahead of the bumper. Inspect `mapping.front_blocked` before driving.

For a supervised straight test on level ground with room to stop, add
[matty-map-stop.json](config/matty-map-stop.json) after the base config.
Keep emergency STOP accessible. This command **drives forward**.

```bash
uv run --locked python -m osgar.record matty/config/matty-go-cam.json matty/config/matty-map-stop.json \
  --duration 30 --params app.max_speed=0.1 app.dist=1
```

A positive signal prevents a forward start or ends the drive with a zero
command. The app waits for the first signal before starting forward.
Reverse and stationary tests ignore it. Both bumpers and STOP remain active.
The node evaluates each synchronized capture after five observations with
points within 1.5 m of the joint. A completely empty near field can leave
the app waiting until the recording ends.

The test looks for three edge-connected 5 cm cells in a straight corridor
22–65 cm ahead of the joint and ±18 cm across. Each needs eight sampled
points 8–15 cm above estimated ground in each of five captures. The wider
height range remains in the periodic map. A negative signal only means no
confirmed cluster. Missing depth does not clear stored votes or trigger a
stop. Slopes can trigger false stops, and the test can miss narrow objects,
overhangs and drops. It does not predict the swept path during turns.

## Night recording

Load [matty-night.json](config/matty-night.json) **after** the camera test
config. This overlay disables RGB and records both 640 × 400 mono views
(`oak.left_im` and `oak.right_im`) in H.265. Depth, IMU, pose, mapping and
drive settings stay unchanged. Start with a stationary recording.

```bash
uv run --locked python -m osgar.record matty/config/matty-go-cam.json matty/config/matty-night.json \
  --duration 30 --params app.max_speed=0 app.steering_deg=0 app.timeout=30
```

The locked DepthAI 3 driver passes both `*_current` values directly to
intensity controls on a 0–1 scale. Start with 0.33 IR flood and 0.5 laser
dot projector. To compare depth with flood alone, repeat the same command
with `oak.laser_projector_current=0` appended to the parameters.

## Pose inputs and outputs

| Input | Meaning |
| --- | --- |
| `odometry` | `platform.odometry` bundle with `status` bits, `speed` in mm/s, `joint_angle` as `[centidegrees]` and `wheel_distances` as four cumulative uint16 millimetre readings |
| `rotation` | `platform.rotation`: ESP32 yaw/pitch/roll in OSGAR centidegrees |
| `orientation_list` | `oak.orientation_list`: batches of `[recording_seconds, accuracy, x, y, z, w]` |

The OSGAR Matty driver publishes
`platform.odometry` ([OSGAR PR #1094](https://github.com/robotika/osgar/pull/1094)).
The DH2 configuration does not start the pose node.

Each estimate publishes one `pose` bundle. Individual streams remain available.
The three spatial poses use OSGAR `[xyz, quaternion_xyzw]`.

| Output | Reference |
| --- | --- |
| `data_time_us` | Odometry input time in integer microseconds since log start. IMU buffering can delay publication. |
| `pose3d` | Central joint position, front-section attitude |
| `rear_pose3d` | Same joint position, rear-section attitude |
| `housing_pose3d` | Nominal camera housing reference, front-section attitude |
| `pose_quality` | Source time, timing/geometry provenance, rejected intervals, model disagreement and limitations |

The origin is the joint at the first synchronized sample. Initial front and
rear yaw are ±half the joint angle. The OAK supplies subsequent front yaw.
Rear yaw equals front yaw minus the measured joint angle, both for the
published attitude and for wheel integration. This assumes a planar joint.
The two sections retain independent pitch and roll. On uneven ground the
joint angle can differ from the difference in horizontal headings.

`pose_quality.projected_joint_yaw_residual_deg` gives the wrapped difference
between the constrained rear yaw and the initially aligned ESP32 yaw before
correction. See the [replay comparison](doc/indoor-yaw.md#rear-yaw-constraint).
Joint Z stays zero. The nominal floor Z is −0.13 m for the measured joint height. Housing Z includes its
rotated lever arm, but does not measure joint heave.

Translation fits four wheel rolling constraints and two axle lateral constraints
using front/rear yaw and finite axle lever-arm changes. Thus stationary steering
can move the joint even when mean wheel travel is zero. This is a planar no-slip
model: constraint RMS reports disagreement, not a complete slip detector.

Supply these values directly or use the robot calibration above (metres).

- `wheel_order`: incoming indices for FL, FR, RL, RR.
- `front_axle`, `rear_axle`, `track`: positive axle-to-joint distances and track.
- `housing_offset`: housing reference relative to joint in front forward/left/up.
- `front_from_fused`, `rear_from_esp`: XYZW rotations mapping each sensor frame
  into its section body frame. Sensor attitudes are right-multiplied by the
  inverse mounting rotation.

Optional settings: `max_gap=0.5` s, `max_wheel_speed=1.5` m/s,
`max_attitude_gap=0.3` s, `max_rear_age=0.15` s,
`geometry_id`, `geometry_verified=false`.

With [OSGAR PR #1105](https://github.com/robotika/osgar/pull/1105), OAK v3
reports each IMU acquisition in seconds since recording start. Use these
times directly, even when batches arrive late. Compare them with color or
depth capture times by dividing the frame microseconds by 1,000,000.
Front attitude uses SLERP
with bracketing samples; rear attitude is the latest preceding status attitude.
Pending statuses await a camera bracket. Startup samples without coverage are
counted as skipped. A nonincreasing OAK acquisition time raises an error requiring
a new clock alignment rather than silently treating a camera reboot as motion.

Serial reports can arrive back-to-back. For positive receive intervals
under 10 ms rejected only for excessive wheel speed, the estimator retries
the speed check with one nominal 100 ms ESP32 period if every signed wheel
increment is within 4 mm of the travel implied by reported speed. This
tolerance covers the 3.1 mm maximum deviation in the M04 threshold tests
with whole-millimetre counters. Recovered poses carry
`pose_quality.batched_odometry=true`. Source times and IMU alignment stay
unchanged. This heuristic cannot recover exact wheel acquisition times.

`ERROR_POWER` indicates a failed servo current read. It remains visible in
`pose_quality.status_bits` and does not invalidate wheel travel on its own.
Encoder faults, preceding encoder faults, excessive gaps and
implausible wheel increments reject translation and rebase wheel counters.
Unknown travel permanently clears `translation_continuous` for that run.
All outputs currently carry `usable_for_driving=false`. Geometry verification
alone does not enable driving. The housing reference is **not** a calibrated
rectified optical frame.

See [DH2 pose replay](../dh2/doc/pose-replay.md)
for an example using recorded odometry bundles.

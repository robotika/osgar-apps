# Matty indoor sensor checks

The [shared configuration](../config/dh2.json) enables the OAK-D Pro IMU.
It records fused orientation, raw acceleration and raw angular velocity at
a nominal 100 Hz with magnetometer fusion disabled. The controller does
not consume these samples.

## Capture camera geometry

Stop other camera users first. Run these commands separately from the
repository root on the computer connected to the camera. Neither command
starts the platform driver.

```bash
uv run --locked python -m dh2.capture_calibration --output /tmp/oak-calibration.json
uv run --locked python -m dh2.capture_depth_metadata --output /tmp/depth-metadata.json
```

Keep these files with the recordings for that device. The first exports
EEPROM data, resized left intrinsics, rectification rotation and IMU-to-left
extrinsics in metres. Check `unavailable` for missing queries. Measure the
camera mounting relative to the chassis separately.

The second opens a passive left-aligned stereo pipeline and records SDK
frame transformations, paired device and host timestamps, IMU samples and
a depth histogram. It runs without the mission networks or color encoder.
Check `transformation_valid` before using a frame's intrinsics. The pinned
DepthAI v3 driver reads `depth_profile` and ignores the former `stereo_mode`
setting. The shared configuration leaves the preset at the driver default.

M04's December sample had 20 depth frames and 175 IMU samples. At 640×400,
the SDK reported focal lengths of 400.14 and 400.21 pixels and principal
point (324.25, 195.83). Use the actual frame metadata for each camera.
Clock offsets from a separate boot do not synchronize mission recordings.

## Record without forward or reverse travel

Use the usual log directory and `OSGAR_LOGS_PREFIX`. Close the lid in its
normal position before measuring attitude. Run from `dh2/` so model paths
resolve correctly. For a stationary baseline keep STOP pressed throughout.

```bash
PYTHONPATH=.. ../.venv/bin/python -m osgar.record config/dh2.json \
  --duration 30 --note 'Stationary IMU baseline' \
  --params app.terminate_on_stop=False app.max_speed=0 app.allow_reverse=False
```

For a scan facing a fixed wall, leave room for both halves to swing.
Zero propulsion still permits steering. This command uses the default STOP
handling. A pressed STOP at launch ends the run. Arrange access and close
the lid before starting with STOP released.

```bash
PYTHONPATH=.. ../.venv/bin/python -m osgar.record config/dh2.json \
  --duration 45 --note 'Zero-speed articulation' \
  --params app.max_speed=0 app.allow_reverse=False
```

## Inspect a recording

Run the [sensor check](../README.md#oak-calibration-and-sensor-checks)
from the repository root. Choose a separate output directory per recording.
The command writes `report.json` and `sensors.png` even if strict checks fail.

With `--require-oak-imu`, a nonzero exit indicates a capture problem.
Inspect the issues for missing frames, depth timing metadata, joint angle
or planar pose, missing or malformed IMU data, nonincreasing timestamps,
gaps over 100 ms or quaternion norm errors over 0.05. Frame counts do not
verify image contents. Check the rates separately. The plots show IMU time relative
to the first sample and platform time relative to log start. OAK v3 now
records IMU acquisition seconds since log start. Older recordings used
device seconds (see [pose replay](pose-replay.md)). Receipt timing
spread does not measure absolute latency.

## M04 reference recordings

In `m04-dh2-261102_*.log`, the first seven runs through 172947 lacked
raw IMU streams despite the configuration flags. Updating the driver on
the robot resolved the issue. Verify the recorded channels after deployment.

| Run | Support | Samples per IMU stream | Camera tilt from flat |
| --- | --- | ---: | ---: |
| 174346 | Flat | 1655 | 0° |
| 174419 | Front right raised | 2005 | 22.19° |
| 174456 | Both front raised | 2125 | 22.16° |
| 174534 | Rear right raised | 2005 | 9.50° |

The four posture runs and two box approaches (175816 and 175940) passed
strict checks. The table summarizes a separate comparison of settled
orientations with the joint near zero. Front-right support tilted the
camera substantially while ESP32 roll stayed near zero. Rear-right support
produced about 20° of ESP32 roll. Treat the two sections independently.

On this M04, the observed conversion from raw axes to fused quaternion
axes was `(x, y, z) -> (-y, -x, -z)`. Comparing mapped gyro with relative
quaternion rotations gave component RMS differences of 0.006–0.010 rad/s
during motion. Verify the convention on other devices. The accelerometer
had a median period of 8.2 ms and gaps up to 16.4 ms despite averaging
100 Hz. Use each sample's timestamp when comparing streams.

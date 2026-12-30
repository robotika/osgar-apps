# Matty articulated pose replay

Run from the repository root with the locked Python 3.10 environment.
Use the calibration from the camera that recorded the log.

Replay requires a recorded `platform.odometry` bundle, `platform.rotation`
and `oak.orientation_list`. For recordings that only have raw ESP32 data,
the [original experimental branch](https://github.com/robotika/osgar-apps/tree/8472eaba67afd50bd50e0d2bf41a88f5f1469e41/dh2)
contains the serial decoder and encoder audit.

## Build and replay a pose log

```bash
uv run --locked python -m dh2.pose_replay \
  /data/matty/m04-matty-go-cam-261229_105815.log \
  --calibration matty/calibration/m04-oak-calibration.json \
  --output /tmp/dh2-poses
uv run --locked python -m osgar.replay \
  /tmp/dh2-poses/m04-matty-go-cam-261229_105815/pose.log --module pose
```

For bundled recordings made before [OSGAR #1105](https://github.com/robotika/osgar/pull/1105),
such as `m04-dh2-261228_140158.log`, add `--legacy-imu` to the first
command. This estimates the device clock offset from the first nonempty
batch. Process the two clock conventions separately.

Each directory contains a replayable `pose.log`, `report.json` and
`pose.png`. The [passive node](../../matty/README.md) uses the central
joint as its position origin. Use the bundle's `data_time_us` for alignment
because waiting for camera IMU samples can delay delivery. The report records
`imu_clock_mode` and `imu_time_offset_s` for the source recording.

## M04 checks and limitations

Check `pose_quality.integrated` and `reasons` before using a trajectory.
After a rejected interval the wheel baseline restarts, and the total missed
travel remains unknown even if subsequent increments are valid.

The M04 model places the housing 21 cm forward and 16 cm above the joint.
It assumes a level floor, 16 cm axle offsets and a 31.5 cm track. Wheel
assignment, rear geometry and mounting rotations remain provisional.
The raw-to-fused conversion comes from the [M04 posture tests](sensors.md).
Replay checks reproducibility. Physical accuracy during wheel slip, tight
turns and changes of elevation remains unverified.

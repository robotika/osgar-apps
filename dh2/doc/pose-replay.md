# Matty encoder checks and articulated pose replay

Run from the repository root with the locked Python 3.10 environment. Keep
the generated files outside Git. Use the [factory calibration](sensors.md)
from the camera that recorded the log.

## Inspect wheel counters

```bash
uv run --locked python -m dh2.encoder_audit \
  /data/matty/m04-dh2-261102_175816.log \
  --output /tmp/dh2-encoders
```

The audit reads the serial stream connected to `platform.esp_data` and
checks ESP32 packets even if the driver did not publish wheel counters.
Each input gets a directory with `status.jsonl`, `intervals.csv`,
`report.json` and `audit.png`. Wheel distances are cumulative millimetres
modulo 65536. Use the signed differences only across accepted intervals.

In 175816 the audit accepted 555 intervals from 596 status packets. Mean
signed wheel travel over accepted intervals was 939 mm, versus 933 mm
from integrating reported speed. Both derive from the same wheels.
Agreement cannot establish the distance travelled on the floor.

## Build and replay a pose log

```bash
uv run --locked python -m dh2.pose_replay --legacy-imu \
  /data/matty/m04-dh2-261102_175816.log \
  /data/matty/m04-dh2-261228_140158.log \
  --calibration /data/matty/m04-dh2-oak-calibration.json \
  --output /tmp/dh2-poses
uv run --locked python -m osgar.replay \
  /tmp/dh2-poses/m04-dh2-261102_175816/pose.log --module pose
```

Both example logs predate [OSGAR #1105](https://github.com/robotika/osgar/pull/1105).
Use `--legacy-imu` only for recordings with device-clock IMU seconds. This
option estimates one offset from the first nonempty batch and writes the
adjusted samples to the derived log. Bundled December 28 logs need it too.

For recordings from the updated OAK v3 driver, omit the flag. The default
uses acquisition seconds since recording start directly. Process the two
clock conventions in separate invocations. The sample layout alone cannot
distinguish them. Regenerate older derived pose logs from the originals
before strict replay because their inputs and quality fields have changed.

Each directory contains a replayable `pose.log`, `report.json` and
`pose.png`. The report identifies the input format.

- **legacy_serial** reconstructs status and attitude from historical serial
  packets at packet completion time. Explicit ESP32 resets require separate
  segments. The October contest logs lack camera orientation, so use the
  encoder audit alone there.
- **native_bundle** reads recorded `platform.odometry` and
  `platform.rotation` directly. Driver publication times can differ from
  serial packet completion times. The audit and pose provider can therefore
  reject different intervals.

Both paths use the same [passive node](../../matty/README.md). Its position
origin is the central joint. Use the bundle's `data_time_us` for alignment
because waiting for camera IMU samples can delay delivery. The report records
`imu_clock_mode` and `imu_time_offset_s` for the source recording.

## M04 checks and limitations

Six November recordings (174346 through 175940) and six December 28
recordings (114656 through 140242) reproduced their derived pose outputs
in strict replay. Every run had at least one break in translation continuity.
Check `pose_quality.integrated` and `reasons` before using a trajectory.
After a rejected interval the wheel baseline restarts, and the total missed
travel remains unknown even if subsequent increments are valid.

The M04 model places the housing 21 cm forward and 16 cm above the joint.
It assumes a level floor, 16 cm axle offsets and a 31.5 cm track. Wheel
assignment, rear geometry and mounting rotations remain provisional.
The raw-to-fused conversion comes from the [M04 posture tests](sensors.md).
Replay checks reproducibility. Physical accuracy during wheel slip, tight
turns and changes of elevation remains unverified.

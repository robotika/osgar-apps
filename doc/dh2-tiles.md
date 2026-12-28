# M04 on 30 cm tiles, 28 December 2026

All three recordings passed strict app replay. Neither bumper activated and
the app reported no defenders. Times below are seconds from recording start.

* **140053** begins facing the doorway with bowls and shoes at the sides.
  The first straight command lasted only 0.11 s. Four longer curved drives
  followed. From 33.26 to 36.56 s pose3d and floor-selected FGI estimated
  −53° and −51° of front rotation. From 42.46 to 45.16 s they estimated +28°
  and +45° and the visual fit missed one step. Do not treat this as a
  straight calibration run.
* **140158** starts in the corridor. Encoder discontinuities at 10.88,
  12.18 and 12.28 s precede the measured interval. The later left turn
  at 22.72–25.92 s lost eight floor-selected tracking steps.
* **140242** starts farther down the corridor. After the first straight
  drive the controller repeatedly entered cone approach, starting at
  22.0 s. The pictures show bags at the far end of the corridor.

## First straight drives

![Grout crossings in projected floor views](dh2-tiles.jpg)

Each orange ring follows one fixed crossing within that row. Cyan rings
mark the manually selected intersections for the endpoint fits. These
are contrast-enhanced projections for inspection. The horizontal grout
spacing in a projected view depends on the angle of the grid.

| Run | RGB capture interval | Tile fit | Wheel + IMU pose3d | FGI lower half | FGI floor mask |
| --- | --- | ---: | ---: | ---: | ---: |
| 140158 | 13.518–16.919 s | 54.7 cm | 56.4 cm | 43.0 cm | 49.8 cm |
| 140242 | 13.516–16.917 s | 59.3 cm | 57.3 cm | 60.8 cm | 59.0 cm |

Distances are net central joint displacements over 34 image intervals,
including part of the deceleration. Matty was still slowing at both
endpoints. There were no rejected pose intervals or missed visual steps
within these windows. The [FGI comparison](dh2-turn-122045.md) uses the
same level camera assumptions and 45 mm floor band as before.

For an encoder-independent check I followed the diagonal grid through
intermediate views to identify the same crossings. I assumed 30 cm between
grout centres in both directions. I fitted each endpoint separately using
7–10 crossings, M04 factory RGB intrinsics scaled to 1920×1080 and factory
distortion. OpenCV planar PnP initialized a robust reprojection fit with
height fixed at 29 cm, allowing position and attitude to vary. I moved
the camera position 21 cm back along its horizontal heading to get the joint.
The tile fit uses no encoder, IMU or stereo measurement.

Manual feature selection, glare, the nominal tile pitch and the camera
model limit accuracy. The tenths of a centimetre show calculation results,
not measurement precision. Pose3d differs from the tile estimates by about
2 cm in opposite directions. These runs give no consistent reason to change
wheel scale. They cannot resolve slip in the earlier sharp turn. The first
corridor run also shows that uninterrupted optical flow can underestimate
travel substantially. A useful next check is to follow the grid through
a turn with enough visible intersections at both ends.

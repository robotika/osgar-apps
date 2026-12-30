# M04 indoor articulation and driving, 29 December 2026

All four stationary `m04-matty-go-cam-261229_*.log` recordings passed strict replay for
both `app` and `pose`. In 103811 STOP was pressed at startup. The only command
was zero speed and steering at +0.215 s, before the first pose. Neither
bumper activated in any run.

The remaining three recordings each contain 266 color and 266 depth frames,
pass the sensor checks and use calibration 14442C10116FDAD600. The table
uses the last published pose, before the final command to centre steering.
All commanded propulsion speeds were zero.

| Run | Target | Joint measured | Front yaw | Rear yaw | Front − joint − rear | Estimated joint Y |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 103846 | 0° | +0.09° | +0.01° | +0.32° | −0.39° | +0.7 mm |
| 104057 | +30° | +29.97° | +14.93° | −23.98° | +8.93° | −54.0 mm |
| 104136 | −30° | −29.97° | −15.31° | +22.61° | −7.95° | +52.1 mm |

![Rear heading comparison](indoor-yaw.png)

On a flat floor the front heading minus the measured joint angle gives
a second estimate of rear heading. In both turns the rear IMU initially
agrees closely, then diverges over several seconds. From +12 s to the end,
all four wheel counters were constant in both turns. Front yaw varied by
less than 0.02° but rear yaw spanned 2.14° and 3.09° respectively.
The opposite signs and slow settling suggest an attitude estimation effect.
The logs alone cannot establish its cause. Compare an offline estimate
using the joint constraint against the current estimator before changing
the live model. Retain independent roll and pitch for the two sections.

At +7.134 s in 104136 the fourth counter went from 205 to 0 mm and back to
205 mm at +7.227 s. The ESP32 flagged the fault. The model rejected both
intervals and marked translation discontinuous. The centred run ended
0.71 mm from its estimated starting position.

The median delay from odometry input to pose publication was 40–49 ms.
The new IMU timestamps were used directly. Rebuilding with `dh2.pose_replay`
and the tracked M04 calibration reproduced all 791 live estimates, including
quality and source times. In 104057 the offline reconstruction also emitted
one extra pose for +30.044 s using an IMU batch logged at +30.111 s after
the app's final zero command at +30.097 s. Compare the common interval.

## Driving tests

All six driving logs passed strict replay for both `app` and `pose`.
Every launch used `app.distance`, which left Go's `dist` at 1.0 m.
In 104500 the recorded configuration contains both `distance=-0.9`
and `dist=1.0`. The app commanded +150 mm/s. The next two runs reversed
by setting a negative speed, still targeting 1 m.

The platform column gives straight-line displacement at the stop command.
Joint position and yaw residual use the latest published MattyPose3D
estimate before that command, which can lag the platform by a sample.
Neither estimate measures physical stopping distance.

| Run | Command | Platform (m) | Joint X, Y (mm) | Front − joint − rear |
| --- | --- | ---: | ---: | ---: |
| 104429 | Forward | 1.004 | 993, −28 | +4.78° |
| 104500 | Forward | 1.006 | 980, −13 | +3.44° |
| 104555 | Reverse | 1.000 | −987, 0 | −1.70° |
| 104620 | Reverse | 1.010 | −999, 6 | −1.00° |
| 104710 | Forward +20°, front bumper | 0.869 | 799, 345 | +2.92° |
| 104750 | Forward +20°, no bumper | 1.008 | 844, 528 | −6.51° |

In 104710 the joint moved from 20.74° at +9.860 s to 23.99° at
+9.964 s and 29.53° around the bumper event. This is consistent with
contact before the switch closed. The front bumper was logged at
+10.469489 s and the zero command at +10.470548 s. In 104750 the
joint stayed within 0.5° of target over the final 0.8 s. The operator
reported a near miss. The log does not establish wall clearance.

Only 104500 lost translation continuity. At +5.516424 and +5.516820 s
two wheel samples arrived 396 µs apart. All four counters advanced
14 mm, consistent with one ordinary period at this speed. The estimator
rejected the second interval as `encoder_jump_or_reset`. Check timestamp
spacing and cumulative travel across adjacent samples before interpreting
this flag as a hardware failure.

## Door threshold, forward and reverse

Both runs passed strict replay for app and pose. With zero steering and
`app.dist` set to +0.9 and −0.9 m, platform displacement reached 901 and
909 mm respectively. Neither bumper activated.

![Front and rear attitude over the threshold](threshold.png)

Angles are relative to the first published attitude in each run. The
horizontal axis uses the absolute mean change in the four wheel counters
at each pose source time, including intervals rejected by the estimator.

| Run | Front roll extrema in travel order | Rear roll extrema in travel order |
| --- | --- | --- |
| 105815 forward | −6.5° at 277 mm, +3.9° at 394 mm | −4.1° at 617 mm, +5.4° at 738 mm |
| 105838 reverse | +3.4° at 521 mm, −6.9° at 647 mm | +4.7° at 212 mm, −4.5° at 334 mm |

The roll peaks swap order on reversing. Corresponding peaks on the two
axles are 340–344 mm apart going forward and 309–313 mm going backward,
close to the nominal 320 mm wheelbase. Pitch follows a similar trend on
both sections. Preserve independent roll when constraining yaw. These
measurements do not establish wheel heights or vertical joint motion.

Both runs repeated the short timestamp interval seen in 104500.
At +8.431220 s the counters advanced by [13, 12, 9, 14] mm in 402 µs.
At +9.481856 s they changed by [−15, −13, −13, −14] mm in 370 µs.
Each rejection marked translation discontinuous. The reverse rejection
occurred after the main roll excursion. Investigate delivery timing
before attributing either rejection to the threshold.

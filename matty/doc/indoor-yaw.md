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

## Rear yaw constraint

Compare merged PR #43 (`4cc55fa`) and the planar joint constraint using
forced pose replay on the same December 29 inputs. Both include the encoder
timing fix. Strict replay against the original recordings differs on the
three timing cases with #43 and on all eleven runs with poses after the
yaw change. The startup STOP run still emits no poses.

The table uses the last available estimate, including any sample after
the stop command. RMS is the mean of per-step constraint errors over
integrated intervals. All values are in millimetres.

| Run | Joint XY, ESP32 yaw | Joint XY, constrained | Mean RMS before → after |
| --- | ---: | ---: | ---: |
| 103846 | 0, 1 | 0, 0 | 0.05 → 0.09 |
| 104057 | −2, −54 | 2, −42 | 0.15 → 0.18 |
| 104136 | −3, 52 | 0, 42 | 0.08 → 0.09 |
| 104429 | 993, −28 | 993, −6 | 0.45 → 0.36 |
| 104500 | 994, −13 | 994, −2 | 0.41 → 0.36 |
| 104555 | −1002, 1 | −1002, −5 | 0.34 → 0.35 |
| 104620 | −999, 6 | −999, 3 | 0.32 → 0.35 |
| 104710 | 799, 345 | 792, 360 | 0.78 → 0.81 |
| 104750 | 844, 528 | 868, 503 | 0.61 → 0.55 |
| 105815 | 888, 33 | 890, 1 | 1.03 → 1.20 |
| 105838 | −897, −17 | −897, 0 | 0.82 → 0.97 |

Both sections retained their pitch and roll to within 1e-10 radians.
Source times, interval decisions and pre-correction yaw residuals matched.
The forward runs ended closer to the commanded axis. Reverse results were
mixed. Both threshold crossings showed increased wheel constraint error
despite smaller final lateral displacement. Independent position measurements
are needed to assess physical accuracy, particularly on uneven ground.

## Steering corrections and wheel agreement

Zero commanded propulsion leaves the steering controller active. From
+12 s onward each stationary run alternated between two adjacent joint
readings. Match wheel counters to pose source timestamps. For the last
column below, repeat the planar fit over the same intervals with rear
yaw equal to front yaw minus the median joint angle of the settled period.
This offline comparison deliberately suppresses any real joint motion.

| Run | Joint step | Changes / intervals | Changes with wheel counts | Mean RMS, measured → fixed joint (mm) |
| --- | ---: | ---: | ---: | ---: |
| 103846 | 0.09° | 75 / 180 | 2 | 0.0790 → 0.0076 |
| 104057 | 0.09° | 68 / 180 | 0 | 0.0673 → 0.0012 |
| 104136 | 0.08° | 66 / 181 | 0 | 0.0612 → 0.0051 |

The two coincidences in 103846 were single millimetre changes on wheel
four. In all three runs the median and 95th percentile of peak absolute
OAK gyro component per interval were the same with and without a joint
change (0.122 and 0.183°/s). A 0.09° rotation about the joint moves an
axle centre only 0.25 mm at a 160 mm radius. Small steering corrections,
mechanical play and sensor quantization remain hard to separate.

For a second yaw estimate, sum (rear right − rear left) wheel increments
over integrated intervals and divide by the nominal 315 mm track. This
checks cumulative **change** in heading, assuming rolling without slip.
The same wheels enter the fit, so this is not independent position truth.

| Run | Rear wheels | ESP32 | Front minus joint |
| --- | ---: | ---: | ---: |
| 104057 | −16.0° | −24.0° | −15.1° |
| 104136 | +16.0° | +22.5° | +14.7° |
| 104429 | +0.4° | −5.0° | −0.2° |
| 104500 | +0.4° | −3.8° | −0.3° |
| 104750 | +55.3° | +60.1° | +53.6° |
| 105815 | −0.2° | +6.9° | +0.1° |
| 105838 | −0.4° | +1.8° | +0.2° |

The threshold crossings need separate investigation. For each integrated
step, attribute its RMS to each group of constraints in proportion to
that group's share of squared residuals, then average the contributions.
The rear wheel contribution rose from 0.138 to 0.264 mm forward and
0.141 to 0.352 mm in reverse. The combined lateral contribution changed
from 0.636 to 0.723 mm forward and 0.393 to 0.380 mm in reverse.

The largest forward joint step (−2.46° at +8.431220 s) coincided with
the 402 µs report spacing. Front yaw barely changed between those host
timestamps. The largest reverse step (+2.02° at +8.272692 s) occurred
outside the short interval. Check sensor timing and terrain effects
before selecting a joint filter.

# M03 outdoor runs, 31 December 2026

All 25 `m03-matty-go-cam-261231_HHMMSS.log` recordings passed strict
replay of app and pose at `8148f36`. All requested 5 m straight at
0.15 m/s with both IR emitters off. The STOP at startup left 24 drives.
Scene labels are interpretations of sampled colour frames. The robot's
front pitch includes mounting and suspension effects. Negative pitch
means nose up. Platform X is the last logged planar coordinate. Neither
wheel travel nor pitch is independent terrain ground truth.

![Pitch and bumper box evidence](m03-outdoor.png)

## Recording index

Pitch and depth are medians after +5.7 s. Depth counts the percentage
of pixels sampled every fourth row and column within 0.3–3 m. The
[rolling map](rolling-map.md) uses 0.5 s snapshots plus contact events.
Box counts snapshots with at least one confirmed cell in the front
bumper region. Contact counts cells there when the bumper activated.

| Run | End | X mm | Pitch ° | Depth % | Box | Contact | Scene |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| 144538 | Front | 4998 | 0.6 | 7 | 9/75 | 6 | Pavers to grass, tree ahead |
| 144636 | Front | 4947 | -2.5 | 12 | 19/74 | 12 | Bank by fence |
| 144731 | Distance | 5011 | -3.9 | 14 | 11/74 | — | Along hedge and woodpile |
| 144836 | Front | 2510 | -0.2 | 13 | 3/41 | 0 | Uneven ground, low branches |
| 144948 | Distance | 4971 | -24 | 11 | 47/75 | — | Sustained steep climb |
| 145034 | STOP | — | — | — | — | — | STOP before motion |
| 145043 | Front | 3237 | -22.2 | 9 | 30/51 | 8 | Climb towards vegetation |
| 145130 | Front | 1448 | -8.1 | 12 | 13/26 | 14 | Largest roll, 42.4° at +13.71 s |
| 145215 | STOP | 4632 | 17.5 | 10 | 1/68 | — | Descent, STOP transition |
| 145305 | Distance | 5001 | 9.5 | 7 | 1/73 | — | Open descent |
| 145357 | Front | 4892 | -12.9 | 8 | 41/74 | 1 | Climb towards planter |
| 145505 | Distance | 5010 | -1.7 | 9 | 4/74 | — | Likely flat reference, straight path |
| 145611 | Distance | 4986 | 3.1 | 13 | 35/74 | — | Bridge crossing |
| 145711 | Distance | 4895 | -5.3 | 12 | 25/74 | — | Log and turn towards shed |
| 145819 | Front | 3655 | -15.1 | 13 | 39/58 | 4 | Steep bank, roll to 28.7° |
| 145915 | Front | 4769 | 11.9 | 10 | 7/73 | 18 | Downhill approach to cylinder |
| 150008 | Front | 605 | 18.7 | 16 | 1/14 | 0 | Short descent by gate |
| 150032 | Front | 2394 | 5.4 | 19 | 10/39 | 4 | Along fence towards post |
| 150120 | Distance | 5002 | -17.4 | 11 | 55/74 | — | Climb through gate |
| 150218 | Distance | 5005 | -3.3 | 9 | 23/73 | — | Sloping lawn |
| 150336 | Front | 3908 | -19.4 | 13 | 42/60 | 4 | Steep climb beside steps |
| 150431 | Distance | 5007 | -3.9 | 10 | 25/73 | — | Shrub to lawn |
| 150523 | Distance | 5013 | -5.5 | 4 | 3/74 | — | Open lawn, sparse depth |
| 150613 | Distance | 4899 | -6.9 | 10 | 27/78 | — | Curving across paving |
| 150706 | STOP | 2862 | -2.6 | 25 | 3/44 | — | Steps and wall, STOP transition |

## What to test next

- The flat reference, bridge, climb and descent in the plot all reached
  their distance targets. A single occupied cell would have interrupted
  all four. For the climb in 144948, the median projected surface was
  40 cm above the nominal horizontal floor in a strip 55–130 cm ahead
  and ±18 cm wide. Relative to the tilted front section's nominal floor
  it was 5 cm. These are medians of frame medians after +6 s with at
  least eight points. Test a local ground estimate against these runs.
- Nine of eleven front contacts had confirmed cells in the box. They
  may include terrain. Inspect 144836 and 150008 as misses. Use 150706
  to evaluate the stair approach separately. It ended with STOP.
- In 145215 and 150706 the servo bus voltage fell from above 10 V to
  below 2.5 V around STOP. Both encoder and current flags appeared.
  Neither run isolates a current-only fault. The other moving runs had
  neither flag. In 145819, two reports at +10.303000 and +10.303401 s
  had increments [16, 12, 10, 17] mm. One wheel missed the 4 mm
  tolerance by 0.1 mm at 141 mm/s. The estimator rejected this interval.

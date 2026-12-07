# Corrected passive-foot supplementary experiments

All runs use me193-cad-passive-v2, four freely pinned feet, ten actuators, estimated all-foot friction 0.8 and 6 V motor limits. These are additional experiments, not the fastest-gait selection or hardware measurements.

The wind, obstacle and disabled-front-left-knee cases hold the selected gait fixed. Inspect actual centroid traces and video before claiming obstacle traversal: a box at x=0.5 m does not prove the robot encountered or crossed it. Failed or reversing cases still document a tested environment/damage scenario, not successful robustness.

The sinusoidal reference uses hand-coded hip/knee sinusoids on all four legs around the finalist's offsets. It is distinct from Cartesian pin-center IK and need not be fast or forward.

Multi-objective runs use the same 8-evaluation budget and seed. Score combines speed, heading/lateral penalties and, in the second run, absolute actuator work per second and peak contact force penalties. Compare all measured quantities; no improvement is assumed. Mechanical work is not electrical consumption. These small single-seed comparisons do not establish statistical superiority. The main study's three-seed curves provide the separate repeated-run evidence.

## Measured outcomes

| Case | COM cm/s | Fell | Final yaw degrees |
|---|---:|---|---:|
| wind | 2.4511 | False | 9.381 |
| obstacle | 1.1205 | False | 6.787 |
| disabled_fl_knee | -0.0566 | True | -25.818 |
| sinusoidal | -1.2065 | False | -1.007 |

Both multi-objective searches selected the same candidate in this budget. No energy or impact improvement was found; the equal bars are real results, not missing data.

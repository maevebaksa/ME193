# Corrected passive-foot supplementary experiments

All runs use the model and exact input hashes in inputs.json, four passive feet, ten actuators, estimated all-foot friction 0.8 and 6 V motor limits. These are additional experiments, not the fastest-gait selection or hardware measurements.

The wind, obstacle and disabled-front-left-knee cases hold the selected gait fixed. Inspect actual centroid traces and video before claiming obstacle traversal: a box at x=0.5 m does not prove the robot encountered or crossed it. Failed or reversing cases still document a tested environment/damage scenario, not successful robustness.

The sinusoidal reference uses hand-coded hip/knee sinusoids on all four legs around the finalist's offsets. It is distinct from Cartesian pin-center IK and need not be fast or forward.

Multi-objective runs use the same 8-evaluation budget and seed. Score uses signed COM speed and, in the second run, absolute actuator work per second and peak contact force penalties; direction is a hard qualification. Compare all measured quantities; no improvement is assumed. Mechanical work is not electrical consumption. These small single-seed comparisons do not establish statistical superiority. The main study's three-seed curves provide the separate repeated-run evidence.

V4 override: all trials start with 3 mm actual sole clearance. The two matched hill climbs each run eight physics evaluations, including the frozen winner as their first evaluation, with seed4 and local ±10% frequency/stroke/lift/duty bounds clipped to generator limits. Stance, arm targets and phase coordination stay fixed. Invalid proposals are recorded separately and excluded from the physics budget. Only actual all-foot lift, direction, upright/no-inversion and ≥0.02 rad active-limit-margin candidates enter the leaderboard. V4 scores use signed COM speed minus the listed work-rate and peak-force penalties, without additional heading/lateral soft penalties. Thirty-second rechecks report qualification separately; no winner is invented if none qualifies.

## Measured outcomes

| Case | COM cm/s | Fell | Final yaw degrees |
|---|---:|---|---:|
| wind | 22.8929 | False | 0.202 |
| obstacle | 2.4585 | True | -0.796 |
| disabled_fl_knee | 2.0000 | True | -99.528 |
| sinusoidal | -1.3829 | False | -0.676 |

Both multi-objective searches selected the same candidate in this budget. No energy or impact improvement was found; the equal bars are real results, not missing data.

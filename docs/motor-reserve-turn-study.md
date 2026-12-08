# Turning under the experimental motor-reserve constraints

These are additional research gaits. They do not replace the earlier gait library, and their speed is not an established physical limit of the robot. The model uses estimated servo gains and a held position target; real LX-16 timed moves may interpolate that target differently. The controller/model audit must be considered before recommending these slower commands for hardware.

The unchanged V5 geometry, mass, contact parameters and nominal 6 V motor envelope were used throughout. Qualification requires raw model PD effort no greater than 80% of the smaller estimated torque available at achieved speed or mean commanded speed; per-joint tracking RMS at most 3 degrees and peak at most 6 degrees; no enforced saturation; and speeds below estimated no-load speed. All ten motors are checked at every post-settle physics step. The existing actual-lift, joint-margin, orientation, tilt, direction and displacement gates also remain in force. These are model-specific criteria, not a measured load factor of safety or thermal rating.

Startup is reported separately. It is not included in the post-settle reserve qualification. The selected right gait has a startup utilization peak of 0.8154, so it must not be described as meeting the 0.8 limit throughout startup.

## Result and selection

The final right candidate is `turns/right_rear_hill/hill_19471/proposal_0006.json`, selected from a separate 12-evaluation hill climb with seed 19471. Every evaluation in that local refinement met the short-trial gates. The selected candidate's 60-second verification, with five seconds settling, measured:

| Quantity | Measured result |
|---|---:|
| Right yaw rate | 0.249886 degrees/s |
| Accumulated right yaw during measured motion | 13.7432 degrees |
| Maximum COM excursion | 4.4346 cm |
| Net planar COM translation | 3.3713 cm |
| Peak estimated torque utilization | 0.786557 |
| Worst joint tracking RMS | 1.8400 degrees |
| Worst joint tracking peak | 4.0205 degrees |
| Actual lifting | All four feet, 19/19 complete cycles each |

The result passes every declared post-settle gate. It is still an arcing turn, not a demonstrated stationary 90-degree pivot. A 90-degree maneuver was not validated; extrapolating this short-angle result would not establish its drift. Compared with its rear-biased warm start's independently verified 0.247069 degrees/s, the sustained yaw-rate gain is only about 1.1%. The larger short-training gain must not be presented as the sustained improvement.

Exact commands, metrics and support/foot telemetry are in `artifacts/cad_motor_reserve_v1/turns/right_rear_hill/verification_60s`; qualification and source hash are in the sibling `verification_60s.json`. The local learning figure is `right_rear_hill/learning_curves.png`.

## What the search established

Compact, slow crawl patterns often met the motor criteria while leaving the front feet on the ground. They were rejected. Moving the front contact forward and increasing weight transfer improved unloading, but did not produce a fully qualified turn in the original linear-stance family. Continuous clearance and unloading penalties were added only to rank failed candidates; the hard lifting and motor criteria were never weakened.

A new smoothstep turn wrapper reused the actual-CAD quadruped trajectory. With inside stroke ratio one, it reproduces all 96 frames and ten motor targets of the qualified forward source exactly. Changing the inside ratio changes its fore/aft sweep without reversing the lifting clock. Independent tests checked FK positions, unchanged lifting heights/phases, fixed arms and absence of passive-foot commands.

The first qualified right fallback used a positive inside stroke and passed the 60-second checks, but moved 13.37 cm while turning only about 11 degrees. Shifting propulsion toward the rear legs substantially reduced that drift. The final local hill climb therefore refined the rear-biased family rather than selecting the fastest short-angle result without regard to translation.

## Evaluation accounting

Interrupted studies remain intact and are not represented as completed equal-budget comparisons.

| Stage | Completed new physics evaluations |
|---|---:|
| Initial compact posture screen | 8 |
| Directed weight-transfer screen | 8 |
| Forward front-contact screen | 8 |
| Initial random feasibility search | 16 |
| Continuously shaped CEM/hill attempt | 28 |
| Smooth forward-derived turn screen | 8 |
| Hip-balance screen | 5 |
| Smooth local methods: CEM 16, hill 16, random 6 | 38 |
| Final rear-biased hill climb | 12 |

The shaped attempt reused the 16 random observations as warm evidence; those are counted once above. Two redundant random replays occurred before cache import and are recorded separately as execution cost. Directed root-level rear-bias/fallback probes and all holdouts are additional validation/design costs, not hidden inside the optimizer budgets. Left-turn optimization and verification have their own records. Exact seeds, proposals, rejected IK attempts, source/model hashes and partial completion states are preserved beside each study.

No old release, physical model, controller gain or production default was changed by these turning studies.

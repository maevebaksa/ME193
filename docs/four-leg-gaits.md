# Four-leg optimization with CAD bracket stops

The current model is `me193-cad-bracket-v3` in `models/cad_bracket`. Each foot rotates freely under gravity within interference limits measured from the actual STEP foot and lower-leg solids. The 10.547 mm COM offset below each pin makes the foot tend to hang sole-down. The simulator initializes feet sole-down, then applies no foot actuator or leveling spring. See [the CAD evidence](bracket-feet-model.md).

The selected gait achieves **4.6788 cm/s whole-body centroid speed** in a 60-second trial, after five seconds settling. The target slew is 3 rad/s; the confirmed 6 V torque-speed envelope is unchanged. All eight leg joints cycle and both arm targets stay fixed. This is a mostly contact-sliding crawl: planned Cartesian pin lift is not proof of real sole clearance. Actual sole angles and contact loads are recorded.

## Optimization and alternatives

The main study compares random search, hill climbing and cross-entropy optimization with three seeds and equal eight-evaluation budgets. It varies frequency, stride, lift, stance duty, fore/rear placement, body height and left/right or rear stroke balance. A separate local refinement explores promising regions. Compact trot variants, deeper/high-lift crawls and six rear-phase shifts are measured alternatives, not invented successes. A paired target-slew study and further timing/lift refinement test 1, 1.5, 2, 2.5 and 3 rad/s without increasing motor capability. The winning commands and exact source records are in `artifacts/cad_quadruped_bracket/final_selection.json`.

The final winner must pass both 30- and 60-second checks: positive COM and complete-cycle body progress, no falls, endpoint yaw within 15 degrees, maximum heading error within 20 degrees, lateral displacement below max(2 cm, 20% of forward distance), at least 0.02 rad active-joint clearance, and no inverted sole at any physics step including initialization/settling. Passive feet must have zero actuator torque. Independent replay checks actual constraints rather than only commanded bounds.

All four feet use nominal sliding friction 0.8. Seven fixed-gait sensitivity runs vary friction, pin damping and per-component PLA mass estimates; their results are in `artifacts/cad_bracket_assumptions`. Favorable sensitivity-case speeds do not replace the nominal optimized result. These deterministic tests are not hardware measurements or confidence intervals.

The current movie, figures and rubric guides are in the two Milestone folders. Historical rigid-foot and inverted-foot traces remain clearly archived. Reproduction source bytes and model/profile/mesh hashes are recorded so the generations cannot be mixed.

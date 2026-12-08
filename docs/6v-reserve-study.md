# 6 V motor-reserve gait study

## Fixed acceptance criteria

This is a separate experimental study. It does not replace the original controller, gait library, model, or milestone results, which remain available for testing. The current v5 mass, CAD geometry, passive bracket-limited feet, grippy contact pads, joint limits, 6 V servo model and controller gains remain unchanged.

For **every one of ten motors at every observed post-settle physics step**, unclipped model PD effort must be at most **80%** of the conservative estimated available torque: a modeled capacity/demand ratio of at least **1.25**. Available torque is the smaller of the values at actual velocity and at the average slew-limited target velocity over the 20 ms command interval. The reference is 1.4709975 N m stall torque and 5.8177642 rad/s no-load speed, joined by the existing symmetric linear approximation. Target velocity is not calculated by differentiating the held command at 500 Hz.

Per-motor tracking error must have **RMS <= 3 degrees and peak <= 6 degrees**. These are explicit engineering screening thresholds, not published manufacturer accuracy under load. They refer to the slew-limited commands actually sent by the simulated controller. Every candidate must also pass actual foot-lift, upright-foot, joint-clearance, body-tilt, no-fall and no-nonfoot-ground-contact checks. Directional progress and turning drift must pass each search's frozen manifest gates.

Post-settle qualification excludes initialization; startup error/reserve are recorded separately. A passing steady gait does not qualify a physical transition from an arbitrary pose. No hardware command or automatic gait deployment is performed by this study.

## Interpretation

The 0.89 cm/s result is a best-found result under the endpoint-PD screening assumptions, not the physical robot's maximum speed. Hardware commands request timed moves, while this simulation holds the final endpoint immediately and measures error against it. This can penalize even ideal timed tracking. See [servo command timing audit](servo-command-timing-audit.md). The firmware control law and loaded response remain unmeasured; neither the older fast results nor this constrained experiment establish hardware safety.

The observer is read-only. It evaluates unclipped feedback demand so the test cannot pass merely because the simulator clips actuator output. The controller gains and motor ratings are not adjusted to make a candidate pass. Nevertheless, feedback demand is not an independent inverse-dynamics load calculation, and the torque-speed envelope is not measured dynamometer data. A passing result is **simulation qualification under explicit assumptions**, not a measured physical factor of safety or thermal endurance rating.

Parameter search varies limb posture, step timing and size, lift, coordination, weight transfer and arm pose. Infeasible candidates may guide progress toward the constraints, but may never become qualified winners. Random search and hill climbing are recorded independently; additional methods and warm posture screens are labeled separately. Failed IK proposals do not count as physics evaluations. Finalists require longer holdouts before publication.

Evidence will be stored under `artifacts/cad_motor_reserve_v1`; each optimizer records its source hashes, proposal parameters, gates and results. The pre-existing speed-only release is retained for honest comparison rather than rewritten.

# Large-step, CAD-constrained gait optimization

This study uses `me193-cad-clearance-v4`: the STEP-derived robot with four gravity-stabilized passive feet, CAD-derived foot/bracket stops, and newly measured upper/lower leg interference bounds. Ten motors remain actuated. Arm targets remain fixed at zero; all eight leg motors move. All four pads use the same assumed grippy coefficient of 0.8. The motor model remains the nominal 6 V torque-speed envelope.

The preceding v3 large-stride study is historical simulation evidence only. Its simplified collision model allowed knee configurations that overlap actual CAD solids. V4 restricts those configurations. The optimizer also requires at least 0.02 rad of actual, all-time clearance from every active joint limit, including settling; a trajectory that pushes against a knee stop cannot qualify.

## Search design

Twelve posture proposals and twelve mechanically distinct family proposals precede the optimizer comparison. The families include two crawl orders, diagonal trot, fore/hind bound, and lateral pace. Invalid IK proposals are recorded, not silently replaced with another trajectory. The best qualified screen becomes the common warm start, shown as iteration zero. Screening is separate from the equal optimizer budgets.

Random search, hill climbing and the cross-entropy method each run seeds 0, 1 and 2. Each receives twelve valid physics evaluations initially. All nine runs extend to twenty-four evaluations if the global best qualified speed improves by more than 1% over iterations 10–12. The first twelve evaluations remain directly comparable if extension occurs. Invalid geometric proposals are saved but do not consume the physics-evaluation budget.

Random search samples the declared box uniformly, conditioned on IK feasibility. Hill climbing perturbs the incumbent with independent Gaussian deviations of 10% of each parameter range and retains improvements. CEM samples batches of six, initially at 18% of each parameter range; its next distribution uses the best three of the batch and incumbent, with a 3.5% range floor on standard deviations. Exact proposals, RNG states and accepted indices are retained. These are finite searches, not proofs of global optimality.

The nominal measurement window covers whole requested gait cycles and at least twelve seconds, after three seconds of settling. Every new trial starts with a one-time 3 mm sole clearance initialization; subsequent motion is fully simulated. Target slew is capped at 5 rad/s while the separate physical 6 V torque-speed envelope remains unchanged. High requested recovery rates can therefore be clipped or poorly tracked rather than receiving stronger simulated motors.

## Qualification and objective

The objective is signed whole-body centroid speed. A qualifying trial must also move its base forward, remain upright, have no inverted sole at any time, stay within the active joint margin, end within 15 degrees of its starting heading, remain within 20 degrees throughout, and satisfy the lateral-displacement bound of max(20 mm, 20% of forward displacement).

Each foot must have at least 2 mm clearance of its entire collision mesh above the ground while carrying less than 0.1 N normal force, continuously for at least 40 ms, in at least 90% of complete gait cycles. This is measured from simulated positions and contact forces at every physics step. Commanded ankle-pin lift alone does not qualify. Incomplete final cycles are excluded. Nonqualifying trials receive a negative search score and cannot outrank a qualifying gait, irrespective of their speed.

The learning-curve plot shows the mean and population standard deviation of best qualified speed across all three seeds, including zero where no candidate qualifies. The common warm start is included at iteration zero. Finalists receive separate 30- and 60-second evaluations after five seconds of settling, exact-CAD clearance review, and independent reproduction. Long-test results must be reported separately from optimizer-window results.

## Evidence files

`manifest.json` specifies bounds, source hashes and evaluation rules. `progress.json` records current counts and histories. Each run has proposal JSON files, invalid-IK reasons, and a checkpoint containing the RNG state. `learning_curves.png` is updated after every physics trial. `summary.json` is created after all equal-budget runs finish. Long evaluations and full telemetry are under `verification/`.

CAD interference limits are based on an ideal-solid overlap threshold of 0.01 cubic millimeters; this is not a measured manufacturing tolerance. Meshes, inertias, motor dynamics and ground friction remain modeling assumptions until hardware calibration. Exact adjacent-knee bounds do not replace the final full-assembly collision review of a selected gait.

## Completed budget

All nine optimizer runs completed 24 physics evaluations: 216 total, plus 180 rejected IK proposals. The separate screening stage used 25 physics evaluations (one initial reference, twelve posture proposals and twelve family proposals). The total search cost is therefore 241 physics evaluations, excluding later holdouts and comparisons. The predeclared extension was triggered by a greater-than-1% late improvement at iteration 11. The first twelve evaluations are preserved separately.

`selected_warm_start.json` identifies the shared 12.6030 cm/s iteration-zero incumbent. `warm_start.json` is the earlier initial reference, before screening; it is not the shared incumbent plotted for the optimizers.

# Turning stability and numerical-model audit

The current model can measure simulated stability; it cannot establish that the physical robot will never tip. The old turning search penalized only net displacement divided by time. A circular excursion returning near its start can therefore score well despite traveling far. Its coefficient also makes 1 cm/s of translation cost only 0.1 degree/s of turning score. Maximum excursion and traveled distance must participate in the new selection criteria, rather than appearing only in later reports.

## Independent observer

`me193/sim/stability.py` observes existing MuJoCo state without modifying control, masses, contacts or solver settings. The runner calls it after the normal physics step and forward update. It reports physics-step COM path length and maximum horizontal excursion, roll/pitch maxima, loaded-foot fractions, actual ground-contact support hulls, COM support margins, ground-wrench center of pressure (COP), non-foot ground contact and maximum penetration. Optional traces are written at approximately 50 Hz.

The hull uses actual loaded contact points, not planned toe positions. Point or collinear support is explicitly undefined for polygon margin. A negative COM margin is a quasi-static warning, not proof of dynamic failure: trotting has momentum. COP is meaningful only with adequate vertical load; it does not predict recovery from a future disturbance. Neither quantity substitutes for perturbation testing or measured hardware feedback. Path length includes gait oscillation and depends on sampling resolution.

Six focused tests pass. They include exact equality of every pre-existing runner metric with and without observation, a symmetric one-kilogram contact-force test giving approximately 9.81 N and centered COP, signed polygon geometry, degenerate support handling and trace output. The nominal one-second smoke comparison is only an instrumentation test, not long-run qualification. Independently summed body-mass COM agrees with MuJoCo subtree COM within 2e-16 m; that initial v4 instrumentation model mass is 2.718931254 kg. The current v5 estimate is 2.534465424 kg.

## Contact and foot assumptions

Actual compiled contacts have `condim=3`: normal force and sliding friction. The nominal `.8 .005 .0001` pad coefficients therefore do not activate explicit torsional or rolling resistance. Multi-point sliding contacts still resist rotation. `condim=4` adds contact-normal torsion; `condim=6` also adds rolling friction. Those latter coefficients have length units and should be fitted to pad behavior rather than interpreted as dimensionless friction. [MuJoCo contact documentation](https://mujoco.readthedocs.io/en/stable/XMLreference.html).

Mesh collision uses convex geometry. It does not reproduce every concavity in the rendered STEP-derived mesh. The current lowest-vertex clearance measurement remains valid against a plane because taking a convex hull preserves a linear height minimum, but contact patches and snagging can differ. Separate exact-solid CAD scans address sampled self-clearance, not dynamic contact compliance. [MuJoCo collision documentation](https://mujoco.readthedocs.io/en/stable/computation.html).

Four passive foot joints have gravity-responsive mass below the pin, small numerical damping, CAD-derived limits and no actuators, springs or friction-loss holding. Foot angle is initialized sole-down only once. No ongoing leveling force is applied. Joint-limit constraints and foot inversions remain explicit diagnostics.

## Inertia, actuator and solver limitations

The XML explicitly supplies inertias and disables geometry-based inertia inference. Rendering and collision meshes do not add a second inferred mass. Tucking the arm changes the articulated whole-robot COM automatically; it does not remove arm mass. Printed-part mass and distributed inertia remain estimates; exact compiled arithmetic is not validation of those physical estimates.

The 6 V actuator envelope remains an estimated symmetric linear torque-speed limit, including braking. Controller gains, damping, reflected armature and the envelope are not measured servo identification. The 5 rad/s target slew ceiling limits commands, not the full physical response; unchanged motor torque limits apply during all gait comparisons.

The nominal solver uses implicit-fast integration, 2 ms steps, 80 iterations, soft contacts and estimated friction. A no-fall trial does not prove numerical convergence. Matched sensitivity checks should compare 1 ms against 2 ms, contact dimensions 3/4/6 with justified coefficients, friction changes, mass/COM perturbations and bounded lateral pushes. Change one assumption at a time, retain the nominal model and report changes in yaw rate, maximum excursion, support statistics and failure gates. Expensive sensitivity trials require coordination; none are claimed by this initial audit.

## Native control and disturbance regression

The new runner control interval and world-frame force-pulse API have24 focused tests, passing together with the six observer checks (30 total). Matched short trials reproduce every non-hash metric from archived nominal and source-derived50Hz runners exactly. Two overlapping force/torque pulses span precisely40 and10 physics steps, sum correctly, clear afterward and measurably alter lateral motion. Invalid pulse containers, malformed individual vectors, boolean/nonfinite values, invalid timing and control intervals below or nonintegral with the physics step are rejected. These tests establish scheduling and disturbance plumbing; they do not establish robustness of a selected gait under a meaningful physical push.

## Revised v5 mass and sampled support

Three independent mass tests verify 22 printed components, the user-anchored 0.350 kg canopy, unchanged non-PLA entries and ten separate 0.054 kg servo assemblies. All 85 component assignments are unique. Link mass-weighted centers and parallel-axis inertia sums agree with both compiled MJCF tensors and URDF. Mesh bytes, geometry, joint restrictions and actuator settings remain identical to v4. This verifies accounting and export, not actual printed-part mass or unmodeled tubing/pad/wire mass.

Saved 50 Hz traces show intermittent dynamic support, not continuous static balance. On the v5 left baseline, COM projection is outside the measured contact hull in 12.36% of samples carrying at least half body weight; the longest sampled episode is about 0.12 s. The worst such sample is at 45.482 s (cycle phase 0.514913): margin -0.166215 m, vertical load 16.08 N, two loaded feet and COP still 0.021205 m inside. The right-tight baseline gives 10.55%, about 0.10 s, and its worst sample at 17.662 s (phase 0.105322): margin -0.112393 m, load 17.54 N, two feet and COP 0.026000 m inside. These are approximate saved-sample statistics, not all-physics-step extrema. They identify useful perturbation phases without claiming that the unperturbed robot must tip.

`analyze_support_trace.py` writes episode records and support/force/contact-count/excursion plots. Both baseline plots were visually inspected. They show recurring brief two-foot support episodes and increasing translation despite modest body tilt.

## Estimated serial command skew

The actual hardware path issues separate immediate `move` packets. Each is ten bytes including headers/checksum; at 115200 baud with 8N1 framing, wire time is about 0.868 ms. Normal gait ticks exclude the two arm joints and therefore issue eight leg packets: about 6.944 ms total transmission, with 6.076 ms between first and last packet completion. Explicit ten-motor setup has about 8.681 ms total and 7.813 ms completion skew. Motor order follows the gait joint dictionary, not a presumed anatomical order.

`scripts/check_serial_skew.py` archives a derived runner and delays targets in that actual order, rounding arrivals upward to the physics step. It preserves the production runner and physical model. This models estimated UART serialization only. USB buffering, operating-system latency, per-servo processing delay and firmware interpolation of the requested move duration are unmeasured; the ideal position-actuator model does not reproduce them. No hardware driver change is made.

The isolated right-tight 60-second replay changed total signed yaw from -96.3598 to -95.8818 degrees (about0.5%), maximum excursion from0.113023 to0.081497m and maximum tilt from4.4363 to4.5283degrees. Minimum active-joint margin remained0.113149rad; actual lifting and no-fall gates passed. This single estimated-delay scenario demonstrates sensitivity, not a guaranteed hardware benefit. Evidence is `artifacts/cad_turn_v2/serial_skew/right_tight_60s`, including source hashes, exact packet order, delayed runner and comparison metrics.

## Independent later-candidate holdouts

The left midpoint candidate (training2.09455deg/s) fails the60s holdout:2.08425deg/s,0.169084m maximum excursion and only24/28 rear-right lift cycles. Its30s stiff-contact case also fails lift, and supply sag exceeds the excursion gate. It is not a qualified replacement despite its short-window speed.

The right-late candidate (training3.14572deg/s, seed19391 proposal36) passes nominal60s at2.981606deg/s with0.105340m maximum excursion. Its24 distinct declared30s sensitivity cases pass22/24. Added150g exceeds excursion at0.160m; half PD gains miss the90% lift gate (front-left8/9 cycles) while remaining upright. All four2N,0.2s pushes at its sampled worst support phase18.022s pass. Doubled gains pass at3.869deg/s; the rate changes illustrate that unmeasured servo dynamics matter. Failures remain in `artifacts/cad_turn_v2/exploratory/right_late/robustness/summary.json`; this is not an all-scenarios robustness qualification or an automatic final selection.

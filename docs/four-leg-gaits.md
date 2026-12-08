# Four-leg walking with CAD clearance constraints

The current model is `me193-cad-clearance-v4` in `models/cad_clearance`. Four feet rotate freely under gravity within CAD-derived bracket limits. The 10.547 mm foot COM offset below each pin tends to keep the sole down; no foot motor or leveling spring is present. The four active knees also have CAD-derived upper/lower interference restrictions. See [model details](clearance-model-v4.md) and [independent knee validation](knee-clearance-validation.md).

The latest study is `artifacts/cad_lift_search/cad_filtered_optimizer`. Its `final_selection.json` records the selected gait, exact 30/60-second measurements and evidence paths. The hand-coded baseline uses rounded parameters: 60 mm stroke, 0.4 Hz, 40 mm planned pin lift and duty factor 0.8. It measures 2.738 cm/s over 60 seconds and genuinely lifts every foot. This baseline is distinct from the stronger screened gait used as the formal optimizers' common warm start.

The selected speed-priority trot uses a 138.97 mm commanded stroke, 1.1046 Hz cycles, 32.99 mm planned pin lift and duty factor 0.5694, with both arm targets at -0.6 rad. Diagonal pairs FL/BR and FR/BL alternate. It reaches **24.451 cm/s**, with maximum heading excursion 10.09 degrees. The earlier extended-arm trot remains the straighter default at **22.489 cm/s** and maximum heading excursion 2.13 degrees. These speeds are measured in 60-second simulation trials with five seconds settling excluded. The final speed improvement also changes leg timing, so it is not attributed solely to arm tucking.

The controller's default `four-leg-fast.json` is the straighter extended-arm trot. `four-leg-speed.json` is the optional tucked variant with more drift, and `manual-baseline.json` is the slower hand-coded crawl. The Milestone movie shows the fastest tucked variant. These are open-loop gait commands, not closed-loop straight-line navigation.

## Walking pattern and controller

All eight leg motors cycle. Each planted ankle pin sweeps backward at constant speed; a velocity-matched recovery curve moves it forward while lifting it. Small fore/aft shifts and differential leg heights transfer weight before recovery. These are motor-driven motions, not external body forces. FK/IK targets the ankle pin; passive sole clearance must be measured separately.

Home/Startup applies the selected gait's initial pose, including both arm targets, over three seconds when requested. Selection alone causes no motion. Walking preserves manual arm control. Published speed assumes the tested arm pose; moving the gripper can change balance. Tucking was tested, not presumed beneficial merely because it reduces some inertia components.

## Optimization evidence

Random search, hill climbing and cross-entropy optimization use three seeds and equal physics-evaluation budgets. The manifest records bounds, seeds, the shared warm start and the rule for extending every run equally. Raw proposals and rejected IK attempts are retained. Short evaluations cover whole cycles and maximize signed centroid speed only after stability, direction, joint-margin, orientation and actual foot-lift checks.

Learning curves distinguish the incumbent including the warm start from the best newly evaluated proposal. A screened warm start is not credited to an optimizer. Figures show variation across all three seeds, including zero variation. Read the completed summary for actual evaluation counts. Stride/frequency screens, arm comparisons and actuator sensitivities are separate diagnostics, not substitutes for learning curves.

The formal comparison completed **216 physics evaluations** (24 × three methods × three seeds), after 25 shared screening evaluations. Its best long-qualified crawl reached 15.085 cm/s. A separate paired-pattern comparison found a feasible faster trot at a taller stance, followed by **12 additional CEM evaluations with seed 19367**. Matched extended/tucked trials reached 22.892 cm/s with the tucked arm. Finally, two **eight-evaluation hill climbs with seed 4**, comparing speed-only and energy/impact-weighted objectives, selected the same 24.451 cm/s long-qualified candidate. No energy/impact improvement was established. The three-seed error bars belong to the formal study; the separate single-seed refinements do not have repeat-run error bars.

Final candidates require 30- and 60-second trials: positive COM and complete-cycle body progress, no fall, endpoint yaw within 15°, maximum heading excursion within 20°, lateral displacement within `max(0.02 m, 0.2 × forward distance)`, at least 0.02 rad actual active-joint margin including settling, and no inverted sole. Independent checks reject joint-stop support and foot actuation, and sample exact CAD self-clearance.

Every foot must keep its entire collision mesh at least 2 mm above the plane, with contact normal force below 0.1 N, continuously for at least 40 ms, in at least 90% of complete cycles. These statistics use every physics step. Planned pin lift or sparse video frames are insufficient.

## Reproduce a published run

```sh
python -m me193.sim run --model models/cad_clearance/robot.xml --gait gaits/cad-clearance/four-leg-fast.json --duration 60 --settle 5 --initial-sole-clearance 0.003 --out artifacts/replay-v4
```

The CLI uses the gait's declared target slew unless explicitly overridden. Add `--video` for a movie. The 3 mm initialization translates only the starting free base; it does not support or reposition the robot during motion. Compare trials with the same initialization.

All four pads use assumed friction 0.8, including their contact edges. Motor behavior remains the estimated 6 V torque-speed envelope. Hardware calibration, friction, servo response and print tolerances remain unmeasured. V1 rigid-foot, v2 inverted-foot and v3 knee-interference speeds are historical. Current videos, figures, full URDF excerpts and rubric guides belong in the two Milestone folders. Discussion-board and portfolio posting still require the user's links and screenshots.

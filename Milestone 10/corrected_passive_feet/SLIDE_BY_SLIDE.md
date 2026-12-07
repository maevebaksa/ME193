# Slide-by-slide assembly guide

## Page 1: Required title

Assets: [images/cad_appearance.png](images/cad_appearance.png)

Caption: Add personal/submission/grace fields; no fabricated data.

## Page 2: CAD and corrected simulation

Assets: [images/cad_simulation_comparison.png](images/cad_simulation_comparison.png)

Caption: CAD appearance beside MuJoCo model; add physical photo if available.

## Page 3: Passive-foot physics

Assets: [MODEL_ASSUMPTIONS.md](MODEL_ASSUMPTIONS.md); [images/link_mass_breakdown.png](images/link_mass_breakdown.png); [FOOT_ANGLE_LIMITS.md](FOOT_ANGLE_LIMITS.md); [images/cad_angular_limits.png](images/cad_angular_limits.png)

Caption: 15links,14hinges,10actuators. Four unactuated foot pins; CAD travel limits and observed motion ranges are distinct quantities. Mass/inertia reassigned without double counting.

## Page 4: Hand-coded gait baseline

Assets: [baseline_60s/centroid.png](baseline_60s/centroid.png); [baseline_60s/motor_telemetry.png](baseline_60s/motor_telemetry.png)

Caption: Four-leg Cartesian crawl; all8leg motors cycle; arms fixed. Read baseline metrics, not finalist speed.

## Page 5: Movement video and sequence

Assets: [selected_movie/gait.mp4](selected_movie/gait.mp4); [selected_movie/frame_sequence.png](selected_movie/frame_sequence.png)

Caption: 30s corrected-model movie when supplied; otherwise movie pending.

## Page 6: Centroid and speed

Assets: [selected_60s/centroid.png](selected_60s/centroid.png); [SPEED_CALCULATION.txt](SPEED_CALCULATION.txt)

Caption: 0.0467883m/s = 4.67883cm/s; full-body COM, separate from cycle-aligned base speed.

## Page 7: Motor traces

Assets: [selected_60s/motor_telemetry.png](selected_60s/motor_telemetry.png)

Caption: Angles rad, velocities rad/s, torques Nm;6V torque-speed envelope,target rate limiter: 3 rad/s.

## Page 8: Forward/inverse kinematics

Assets: [images/fk_ik_pin_paths.png](images/fk_ik_pin_paths.png); [FK_IK.txt](FK_IK.txt)

Caption: FK/IK targets foot-pin centers. Freely rotating feet change sole/centroid orientation; do not call these foot-centroid trajectories.

## Page 9: Random/hill-climber/CEM learning curves

Assets: [optimization/learning_curves.png](optimization/learning_curves.png)

Caption: Main study:72 evaluations,8 per method/seed and3 seeds each. Mean plus/minus SD across seeds. A zero means no qualifying candidate yet, not a measured stationary robot. See copied qualified histories and manifest; long qualification remains separate.

## Page 10: Model limitations and verification

Assets: [selected_60s/metrics.json](selected_60s/metrics.json)

Caption: Show measured heading,lateral drift,actual joint margins and falls. Contact coefficients and pin damping remain assumptions.

## Page 11: Model generations and baseline comparison

Assets: [MODEL_VERSION_NOTE.md](MODEL_VERSION_NOTE.md)

Caption: Old rigid-foot and inverted-foot results are superseded. The corrected-model baseline and final nominal result have their own measured speeds and target-rate settings.

## Page 12: Other coordination patterns and postures

Assets: [images/pattern_posture_comparison.png](images/pattern_posture_comparison.png); [optimization/search_summary.json](optimization/search_summary.json)

Caption: Actual corrected-model experiments. Report failed or slower patterns honestly; do not infer lift-clear walking from planned pin trajectories.

## Page 13: Foot orientation close-ups

Assets: [images/side_foot_detail.png](images/side_foot_detail.png); [images/rear_foot_detail.png](images/rear_foot_detail.png); [images/foot_detail_provenance.json](images/foot_detail_provenance.json)

Caption: Actual corrected simulation views. Red arrows show measured outward sole normals; arrows are visual overlays, not forces or cosmetic foot rotations.

## Page 14: Software target-rate comparison

Assets: [optimization/cap_comparison.png](optimization/cap_comparison.png); [optimization/target_rate_study/summary.json](optimization/target_rate_study/summary.json)

Caption: Compare measured target-rate settings with the same6V motor torque-speed envelope. Later cap/refinement trials are separate from the main72-evaluation method comparison.

## Page 15: Alternative phase coordination

Assets: [extras/phase_coordination/comparison.png](extras/phase_coordination/comparison.png); [extras/phase_coordination/summary.json](extras/phase_coordination/summary.json)

Caption: Six measured rear-phase variants and two long verifications form a separate experiment. Read their own target-rate limits and durations; do not combine scores with the main optimization.

## Page 16: Fixed-gait assumption sensitivity

Assets: [extras/sensitivity/sensitivity.png](extras/sensitivity/sensitivity.png); [extras/sensitivity/summary.json](extras/sensitivity/summary.json)

Caption: One selected gait tested under separately varied contact friction, passive damping and printed-mass assumptions. Variant mass changes recompute component COM/inertia. These are sensitivity scenarios, not measured uncertainty distributions or reoptimized winners; the fastest scenario is NOT the nominal optimizer result.

## Page 17: Observed foot orientation

Assets: [images/sole_angles.png](images/sole_angles.png); [selected_60s/foot_telemetry.csv](selected_60s/foot_telemetry.csv)

Caption: All four observed sole angles through the actual trial. Zero means sole-down;180degrees means inverted. These are measurements from simulation, not cosmetic mesh rotations.

## Page 18: Measured stance and unloading

Assets: [images/foot_stance_unloading.png](images/foot_stance_unloading.png); [FOOT_CONTACT_EXPLANATION.txt](FOOT_CONTACT_EXPLANATION.txt); [selected_60s/foot_contact.csv](selected_60s/foot_contact.csv)

Caption: Normal-force thresholds classify loaded/unloaded samples. Do not call commanded recovery a successful swing unless contact evidence supports it.

## Page 19: Final gait selection: separate local refinement

Assets: [optimization/local_refinement_curve.png](optimization/local_refinement_curve.png); [optimization/FINAL_REPORT.md](optimization/FINAL_REPORT.md)

Caption: The final gait was selected after additional local refinement and30/60s verification. Do not attribute this final speed directly to the equal-budget random/hill-climber/CEM comparison. All4 feet require assumedμ=.8.

## Page 20: Hand-coded sinusoidal comparison

Assets: [extras/sinusoidal/motor_telemetry.png](extras/sinusoidal/motor_telemetry.png); [extras/sinusoidal/centroid.png](extras/sinusoidal/centroid.png)

Caption: sinusoidal: COM-1.7287cm/s, stayed upright, final yaw-0.24degrees. Four-leg joint-space sinusoid, distinct from IK crawl; its pure sinusoid has no trajectory target-rate limiter.

## Page 21: Wind and obstacle experiments

Assets: [extras/wind/centroid.png](extras/wind/centroid.png); [extras/obstacle/centroid.png](extras/obstacle/centroid.png)

Caption: wind: COM4.6977cm/s, stayed upright, final yaw-6.19degrees. obstacle: COM1.1184cm/s, stayed upright, final yaw-4.04degrees. A placed obstacle does not establish encounter or successful traversal; inspect the actual trace.

## Page 22: Disabled front-left knee

Assets: [extras/disabled_fl_knee/motor_telemetry.png](extras/disabled_fl_knee/motor_telemetry.png); [extras/disabled_fl_knee/centroid.png](extras/disabled_fl_knee/centroid.png)

Caption: disabled_fl_knee: COM1.9823cm/s, stayed upright, final yaw-63.37degrees. Remaining upright does not establish robust forward locomotion; apply the same directional gates.

## Page 23: Matched multi-objective comparison

Assets: [extras/multiobjective_comparison.png](extras/multiobjective_comparison.png); [extras/multiobjective_comparison.json](extras/multiobjective_comparison.json)

Caption: Matched search budgets compare a speed objective with energy/impact penalties; see the copied result JSON for exact seed, budget and duration. Compare measured outcomes; no energy/impact improvement is assumed. Mechanical work is not electrical consumption; single-seed comparison is not statistical superiority.

## Final page: exact rubric checklist

Available points are reproduced below. Proposed claims apply only after the linked slides are assembled. Maximum assignment grade100; final grading belongs to the instructor. Adjust page numbers after adding XML continuation slides.

| Points | Exact wording | Suggested page | Status | Proposed points |
|---:|---|---|---|---:|
| 5 | Title page correct and complete | 1 | Personal fields required | 0 |
| 5 | Slides nicely formatted (e.g. consistent fonts/sizes, aligned images/text) | All | Formatting required | 0 |
| 10 | robot moving (frames + link to video) | 5–6 | Ready | 10 |
| 10 | Learning curve (best speed as function of iteration) – Random search | 9 left panel | Ready | 10 |
| 10 | Learning curve (best speed as function of iteration) – Hill climber | 9 middle panel | Ready | 10 |
| 10 | Learning curve (best speed as function of iteration) – Other (e.g. GA, RL) | 9 right panel | Ready | 10 |
| 10 | Learning curve error bars show from multiple runs | 9 | Ready | 10 |
| 10 | plots of motor speed/position/torques | 7 | Ready | 10 |
| 10 | Multi-objective optimizations (maximize energy efficiency, minimize impact) | 23 | Ready | 10 |
| 10 | Other goals tried (e.g. jumping, turning) | Not attempted | No claim | 0 |
| 10 | Other environments tried (e.g. obstacles, wind) | 21 | Ready | 10 |
| 10 | Other damage scenarios (e.g. motor disabled) | 22 | Ready | 10 |
| 10 | post video of your optimized robot gait on your online portfolio (include screenshot and link) | Pending | Not posted | 0 |

Only newly run corrected-model extras can support the listed claims; historical rigid-foot data are excluded. Add real discussion-board/portfolio screenshots and URLs only after posting. [Contact requirement](CONTACT_REQUIREMENT.txt): selected straight speed assumes ALL FOUR feet have sliding friction0.8. Different pad conditions require their own measured qualification; do not reuse results across model versions.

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

Caption: 0.2445078m/s = 24.45078cm/s; full-body COM, separate from cycle-aligned base speed.

## Page 7: Motor traces

Assets: [selected_60s/motor_telemetry.png](selected_60s/motor_telemetry.png)

Caption: Angles rad, velocities rad/s, torques Nm;6V torque-speed envelope,target rate limiter: 5 rad/s.

## Page 8: Forward/inverse kinematics

Assets: [images/fk_ik_pin_paths.png](images/fk_ik_pin_paths.png); [FK_IK.txt](FK_IK.txt)

Caption: FK/IK targets foot-pin centers. Freely rotating feet change sole/centroid orientation; do not call these foot-centroid trajectories.

## Page 9: Random/hill-climber/CEM learning curves

Assets: [optimization/learning_curves.png](optimization/learning_curves.png)

Caption: Completed formal optimizer evaluations: 216; per run: {"random_0": 24, "random_1": 24, "random_2": 24, "hillclimb_0": 24, "hillclimb_1": 24, "hillclimb_2": 24, "cem_0": 24, "cem_1": 24, "cem_2": 24}. Methods: ['random', 'hillclimb', 'cem']; seeds: [0, 1, 2]. Curves show best qualifying signed COM speed, mean plus/minus population standard deviation across seeds. Iteration zero is the shared warm start, outside each optimizer budget. Posture/family screening and later 30/60-second qualification are separate. Selection window: ceil(12*frequency)/frequency seconds plus 0.004 s; at least twelve seconds, whole nominal cycles; settling: 3 s. See extension_decision.json for any equal-budget extension; no diagnostic grid is counted as an optimizer run.

## Page 10: Model limitations and verification

Assets: [selected_60s/metrics.json](selected_60s/metrics.json)

Caption: Show measured heading,lateral drift,actual joint margins and falls. Contact coefficients and pin damping remain assumptions.

## Page 11: Formal optimizer attribution and later finalist

Assets: [optimization/optimizer_selection.json](optimization/optimizer_selection.json); [verification/final_selection.json](verification/final_selection.json); [optimization/screening_accounting.json](optimization/screening_accounting.json); [optimization/summary.json](optimization/summary.json)

Caption: optimizer_selection identifies the winner of the216-evaluation formal crawl comparison, not the later fastest trot. final_selection identifies the promoted gait after the separate taller-stance pattern comparison,12-evaluation trot CEM, matched arm test and supplementary matched8-evaluation objective studies. Screening and holdouts are separate costs. The rounded hand-coded baseline is not the screened shared warm start.

## Page 12: Earlier crawl arm comparison

Assets: [comparisons/arm_comparison/com_inertia_comparison.json](comparisons/arm_comparison/com_inertia_comparison.json); [comparisons/arm_comparison/comparison.json](comparisons/arm_comparison/comparison.json); [comparisons/arm_comparison/extended_reference.json](comparisons/arm_comparison/extended_reference.json); [comparisons/arm_comparison/source_gait.json](comparisons/arm_comparison/source_gait.json); [comparisons/arm_comparison/tucked_gait.json](comparisons/arm_comparison/tucked_gait.json); [comparisons/arm_comparison.png](comparisons/arm_comparison.png)

Caption: Posthoc matched comparison, outside the216 formal optimizer evaluations. The taller-stance trot adds a separate12-evaluation CEM, followed by matched extended/tucked-arm tests and two supplementary8-evaluation objective studies. Earlier crawl arm failures do not describe the final trot. Read actual speed, lift and directional qualification; a faster unqualified result is not a winner.

## Page 13: Earlier locomotion-pattern comparison

Assets: [comparisons/pattern_comparison/crawl_0.8.json](comparisons/pattern_comparison/crawl_0.8.json); [comparisons/pattern_comparison/crawl_1.0.json](comparisons/pattern_comparison/crawl_1.0.json); [comparisons/pattern_comparison/crawl_1.2.json](comparisons/pattern_comparison/crawl_1.2.json); [comparisons/pattern_comparison/manifest.json](comparisons/pattern_comparison/manifest.json); [comparisons/pattern_comparison/paired_screen.json](comparisons/pattern_comparison/paired_screen.json); [comparisons/pattern_comparison/summary.json](comparisons/pattern_comparison/summary.json); [comparisons/pattern_comparison/trot_0.8.json](comparisons/pattern_comparison/trot_0.8.json); [comparisons/pattern_comparison/trot_1.0.json](comparisons/pattern_comparison/trot_1.0.json); [comparisons/pattern_comparison/trot_1.2.json](comparisons/pattern_comparison/trot_1.2.json)

Caption: Posthoc matched comparison, outside the216 formal optimizer evaluations. The taller-stance trot adds a separate12-evaluation CEM, followed by matched extended/tucked-arm tests and two supplementary8-evaluation objective studies. Earlier crawl arm failures do not describe the final trot. Read actual speed, lift and directional qualification; a faster unqualified result is not a winner.

## Page 14: Taller-stance pattern comparison and separate trot CEM

Assets: [comparisons/pattern_comparison_tall/cem_progress.json](comparisons/pattern_comparison_tall/cem_progress.json); [comparisons/pattern_comparison_tall/cem_proposal_000.json](comparisons/pattern_comparison_tall/cem_proposal_000.json); [comparisons/pattern_comparison_tall/cem_proposal_001.json](comparisons/pattern_comparison_tall/cem_proposal_001.json); [comparisons/pattern_comparison_tall/cem_proposal_002.json](comparisons/pattern_comparison_tall/cem_proposal_002.json); [comparisons/pattern_comparison_tall/cem_proposal_003.json](comparisons/pattern_comparison_tall/cem_proposal_003.json); [comparisons/pattern_comparison_tall/cem_proposal_004.json](comparisons/pattern_comparison_tall/cem_proposal_004.json); [comparisons/pattern_comparison_tall/cem_proposal_005.json](comparisons/pattern_comparison_tall/cem_proposal_005.json); [comparisons/pattern_comparison_tall/cem_proposal_006.json](comparisons/pattern_comparison_tall/cem_proposal_006.json); [comparisons/pattern_comparison_tall/cem_proposal_007.json](comparisons/pattern_comparison_tall/cem_proposal_007.json); [comparisons/pattern_comparison_tall/cem_proposal_008.json](comparisons/pattern_comparison_tall/cem_proposal_008.json); [comparisons/pattern_comparison_tall/cem_proposal_009.json](comparisons/pattern_comparison_tall/cem_proposal_009.json); [comparisons/pattern_comparison_tall/cem_proposal_010.json](comparisons/pattern_comparison_tall/cem_proposal_010.json); [comparisons/pattern_comparison_tall/cem_proposal_011.json](comparisons/pattern_comparison_tall/cem_proposal_011.json); [comparisons/pattern_comparison_tall/crawl_0.8.json](comparisons/pattern_comparison_tall/crawl_0.8.json); [comparisons/pattern_comparison_tall/crawl_1.0.json](comparisons/pattern_comparison_tall/crawl_1.0.json); [comparisons/pattern_comparison_tall/crawl_1.2.json](comparisons/pattern_comparison_tall/crawl_1.2.json); [comparisons/pattern_comparison_tall/manifest.json](comparisons/pattern_comparison_tall/manifest.json); [comparisons/pattern_comparison_tall/paired_screen.json](comparisons/pattern_comparison_tall/paired_screen.json); [comparisons/pattern_comparison_tall/summary.json](comparisons/pattern_comparison_tall/summary.json); [comparisons/pattern_comparison_tall/trot_0.8.json](comparisons/pattern_comparison_tall/trot_0.8.json); [comparisons/pattern_comparison_tall/trot_1.0.json](comparisons/pattern_comparison_tall/trot_1.0.json); [comparisons/pattern_comparison_tall/trot_1.2.json](comparisons/pattern_comparison_tall/trot_1.2.json); [comparisons/pattern_comparison_tall/trot_cem_learning_curve.png](comparisons/pattern_comparison_tall/trot_cem_learning_curve.png)

Caption: Posthoc matched comparison, outside the216 formal optimizer evaluations. The taller-stance trot adds a separate12-evaluation CEM, followed by matched extended/tucked-arm tests and two supplementary8-evaluation objective studies. Earlier crawl arm failures do not describe the final trot. Read actual speed, lift and directional qualification; a faster unqualified result is not a winner.

## Page 15: Final trot fixed-arm comparison

Assets: [comparisons/arm_comparison_trot/com_inertia_comparison.json](comparisons/arm_comparison_trot/com_inertia_comparison.json); [comparisons/arm_comparison_trot/comparison.json](comparisons/arm_comparison_trot/comparison.json); [comparisons/arm_comparison_trot/extended_reference.json](comparisons/arm_comparison_trot/extended_reference.json); [comparisons/arm_comparison_trot/manifest.json](comparisons/arm_comparison_trot/manifest.json); [comparisons/arm_comparison_trot/source_gait.json](comparisons/arm_comparison_trot/source_gait.json); [comparisons/arm_comparison_trot/tucked_gait.json](comparisons/arm_comparison_trot/tucked_gait.json)

Caption: Posthoc matched comparison, outside the216 formal optimizer evaluations. The taller-stance trot adds a separate12-evaluation CEM, followed by matched extended/tucked-arm tests and two supplementary8-evaluation objective studies. Earlier crawl arm failures do not describe the final trot. Read actual speed, lift and directional qualification; a faster unqualified result is not a winner.

## Page 16: Why larger steps improved speed

Assets: [comparisons/speed_diagnosis/v4_speed_comparison.png](comparisons/speed_diagnosis/v4_speed_comparison.png); [comparisons/speed_diagnosis/README.md](comparisons/speed_diagnosis/README.md); [comparisons/speed_diagnosis/CONTEXT.md](comparisons/speed_diagnosis/CONTEXT.md)

Caption: Read-only v4 baseline versus extended-arm trot replay; nominal stride/timing, measured speed and contact slip. Final tucked-arm speed is a separate trial. No diagnostic replay is counted as optimizer learning.

## Page 17: Controller update timing sensitivity

Assets: [comparisons/control_timing/COMPARISON_NOTE.md](comparisons/control_timing/COMPARISON_NOTE.md); [comparisons/control_timing/timing_manifest.json](comparisons/control_timing/timing_manifest.json); [comparisons/control_timing/metrics.json](comparisons/control_timing/metrics.json)

Caption: Same selected commands and motor physics with a separately archived controller-rate runner. Report measured timing sensitivity without adding this trial to the optimizer curve or replacing its nominal result.

## Page 18: Actual foot-clearance qualification

Assets: [images/foot_clearance_verification.png](images/foot_clearance_verification.png); [FOOT_LIFT_EXPLANATION.md](FOOT_LIFT_EXPLANATION.md); [selected_60s/foot_clearance.csv](selected_60s/foot_clearance.csv)

Caption: Meets the actual-lift simulation contract. Requires>=2mm whole collision-mesh clearance, force<0.1N for>=40ms in>=90% of complete cycles on every leg. Plot samples are50Hz; physics-step episodes determine qualification.

## Page 19: Model generations and baseline comparison

Assets: [MODEL_VERSION_NOTE.md](MODEL_VERSION_NOTE.md)

Caption: Old rigid-foot and inverted-foot results are superseded. The corrected-model baseline and final nominal result have their own measured speeds and target-rate settings.

## Page 20: Observed foot orientation

Assets: [images/sole_angles.png](images/sole_angles.png); [selected_60s/foot_telemetry.csv](selected_60s/foot_telemetry.csv)

Caption: All four observed sole angles through the actual trial. Zero means sole-down;180degrees means inverted. These are measurements from simulation, not cosmetic mesh rotations.

## Page 21: Measured stance and unloading

Assets: [images/foot_stance_unloading.png](images/foot_stance_unloading.png); [FOOT_CONTACT_EXPLANATION.txt](FOOT_CONTACT_EXPLANATION.txt); [selected_60s/foot_contact.csv](selected_60s/foot_contact.csv)

Caption: Normal-force thresholds classify loaded/unloaded samples. Do not call commanded recovery a successful swing unless contact evidence supports it.

## Page 22: Hand-coded sinusoidal comparison

Assets: [extras/sinusoidal/motor_telemetry.png](extras/sinusoidal/motor_telemetry.png); [extras/sinusoidal/centroid.png](extras/sinusoidal/centroid.png)

Caption: sinusoidal: COM-1.3829cm/s, stayed upright, final yaw-0.68degrees. Four-leg joint-space sinusoid, distinct from IK crawl; its pure sinusoid has no trajectory target-rate limiter.

## Page 23: Wind and obstacle experiments

Assets: [extras/wind/centroid.png](extras/wind/centroid.png); [extras/obstacle/centroid.png](extras/obstacle/centroid.png); [extras/GAIT_REFERENCE.md](extras/GAIT_REFERENCE.md)

Caption: wind: COM22.8929cm/s, stayed upright, final yaw0.20degrees. obstacle: COM2.4585cm/s, fell, final yaw-0.80degrees. Earlier22.892284cm/s reference commands; see GAIT_REFERENCE, not the final refined candidate. A placed obstacle does not establish encounter or successful traversal; inspect the actual trace.

## Page 24: Disabled front-left knee

Assets: [extras/disabled_fl_knee/motor_telemetry.png](extras/disabled_fl_knee/motor_telemetry.png); [extras/disabled_fl_knee/centroid.png](extras/disabled_fl_knee/centroid.png); [extras/GAIT_REFERENCE.md](extras/GAIT_REFERENCE.md)

Caption: disabled_fl_knee: COM2.0000cm/s, fell, final yaw-99.53degrees. Earlier22.892284cm/s reference commands; see GAIT_REFERENCE. Remaining upright does not establish robust forward locomotion; apply the same directional gates.

## Page 25: Matched multi-objective comparison

Assets: [extras/multiobjective_comparison.png](extras/multiobjective_comparison.png); [extras/multiobjective_comparison.json](extras/multiobjective_comparison.json); [extras/SUPPLEMENTARY_BUDGET.md](extras/SUPPLEMENTARY_BUDGET.md)

Caption: Matched search budgets compare a speed objective with energy/impact penalties; see the copied result JSON for exact seed, budget and duration. Compare measured outcomes; no energy/impact improvement is assumed. Mechanical work is not electrical consumption; single-seed comparison is not statistical superiority.

## Page 26: Full URDF link: base

Assets: [urdf_slides/link_base.png](urdf_slides/link_base.png); [urdf_slides/link_base.xml](urdf_slides/link_base.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 27: Full URDF link: fl_upper

Assets: [urdf_slides/link_fl_upper.png](urdf_slides/link_fl_upper.png); [urdf_slides/link_fl_upper.xml](urdf_slides/link_fl_upper.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 28: Full URDF joint: fl_hip

Assets: [urdf_slides/joint_fl_hip.png](urdf_slides/joint_fl_hip.png); [urdf_slides/joint_fl_hip.xml](urdf_slides/joint_fl_hip.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 29: Full URDF link: fl_lower

Assets: [urdf_slides/link_fl_lower.png](urdf_slides/link_fl_lower.png); [urdf_slides/link_fl_lower.xml](urdf_slides/link_fl_lower.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 30: Full URDF joint: fl_knee

Assets: [urdf_slides/joint_fl_knee.png](urdf_slides/joint_fl_knee.png); [urdf_slides/joint_fl_knee.xml](urdf_slides/joint_fl_knee.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 31: Full URDF link: rl_upper

Assets: [urdf_slides/link_rl_upper.png](urdf_slides/link_rl_upper.png); [urdf_slides/link_rl_upper.xml](urdf_slides/link_rl_upper.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 32: Full URDF joint: rl_hip

Assets: [urdf_slides/joint_rl_hip.png](urdf_slides/joint_rl_hip.png); [urdf_slides/joint_rl_hip.xml](urdf_slides/joint_rl_hip.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 33: Full URDF link: rl_lower

Assets: [urdf_slides/link_rl_lower.png](urdf_slides/link_rl_lower.png); [urdf_slides/link_rl_lower.xml](urdf_slides/link_rl_lower.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 34: Full URDF joint: rl_knee

Assets: [urdf_slides/joint_rl_knee.png](urdf_slides/joint_rl_knee.png); [urdf_slides/joint_rl_knee.xml](urdf_slides/joint_rl_knee.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 35: Full URDF link: rr_upper

Assets: [urdf_slides/link_rr_upper.png](urdf_slides/link_rr_upper.png); [urdf_slides/link_rr_upper.xml](urdf_slides/link_rr_upper.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 36: Full URDF joint: rr_hip

Assets: [urdf_slides/joint_rr_hip.png](urdf_slides/joint_rr_hip.png); [urdf_slides/joint_rr_hip.xml](urdf_slides/joint_rr_hip.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 37: Full URDF link: rr_lower

Assets: [urdf_slides/link_rr_lower.png](urdf_slides/link_rr_lower.png); [urdf_slides/link_rr_lower.xml](urdf_slides/link_rr_lower.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 38: Full URDF joint: rr_knee

Assets: [urdf_slides/joint_rr_knee.png](urdf_slides/joint_rr_knee.png); [urdf_slides/joint_rr_knee.xml](urdf_slides/joint_rr_knee.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 39: Full URDF link: fr_upper

Assets: [urdf_slides/link_fr_upper.png](urdf_slides/link_fr_upper.png); [urdf_slides/link_fr_upper.xml](urdf_slides/link_fr_upper.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 40: Full URDF joint: fr_hip

Assets: [urdf_slides/joint_fr_hip.png](urdf_slides/joint_fr_hip.png); [urdf_slides/joint_fr_hip.xml](urdf_slides/joint_fr_hip.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 41: Full URDF link: fr_lower

Assets: [urdf_slides/link_fr_lower.png](urdf_slides/link_fr_lower.png); [urdf_slides/link_fr_lower.xml](urdf_slides/link_fr_lower.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 42: Full URDF joint: fr_knee

Assets: [urdf_slides/joint_fr_knee.png](urdf_slides/joint_fr_knee.png); [urdf_slides/joint_fr_knee.xml](urdf_slides/joint_fr_knee.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 43: Full URDF link: arm_upper

Assets: [urdf_slides/link_arm_upper.png](urdf_slides/link_arm_upper.png); [urdf_slides/link_arm_upper.xml](urdf_slides/link_arm_upper.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 44: Full URDF joint: arm_l

Assets: [urdf_slides/joint_arm_l.png](urdf_slides/joint_arm_l.png); [urdf_slides/joint_arm_l.xml](urdf_slides/joint_arm_l.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 45: Full URDF link: arm_lower

Assets: [urdf_slides/link_arm_lower.png](urdf_slides/link_arm_lower.png); [urdf_slides/link_arm_lower.xml](urdf_slides/link_arm_lower.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 46: Full URDF joint: arm_r

Assets: [urdf_slides/joint_arm_r.png](urdf_slides/joint_arm_r.png); [urdf_slides/joint_arm_r.xml](urdf_slides/joint_arm_r.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 47: Full URDF link: fl_pad

Assets: [urdf_slides/link_fl_pad.png](urdf_slides/link_fl_pad.png); [urdf_slides/link_fl_pad.xml](urdf_slides/link_fl_pad.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 48: Full URDF joint: fl_foot_pin

Assets: [urdf_slides/joint_fl_foot_pin.png](urdf_slides/joint_fl_foot_pin.png); [urdf_slides/joint_fl_foot_pin.xml](urdf_slides/joint_fl_foot_pin.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 49: Full URDF link: rl_pad

Assets: [urdf_slides/link_rl_pad.png](urdf_slides/link_rl_pad.png); [urdf_slides/link_rl_pad.xml](urdf_slides/link_rl_pad.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 50: Full URDF joint: rl_foot_pin

Assets: [urdf_slides/joint_rl_foot_pin.png](urdf_slides/joint_rl_foot_pin.png); [urdf_slides/joint_rl_foot_pin.xml](urdf_slides/joint_rl_foot_pin.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 51: Full URDF link: rr_pad

Assets: [urdf_slides/link_rr_pad.png](urdf_slides/link_rr_pad.png); [urdf_slides/link_rr_pad.xml](urdf_slides/link_rr_pad.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 52: Full URDF joint: rr_foot_pin

Assets: [urdf_slides/joint_rr_foot_pin.png](urdf_slides/joint_rr_foot_pin.png); [urdf_slides/joint_rr_foot_pin.xml](urdf_slides/joint_rr_foot_pin.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 53: Full URDF link: fr_pad

Assets: [urdf_slides/link_fr_pad.png](urdf_slides/link_fr_pad.png); [urdf_slides/link_fr_pad.xml](urdf_slides/link_fr_pad.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Page 54: Full URDF joint: fr_foot_pin

Assets: [urdf_slides/joint_fr_foot_pin.png](urdf_slides/joint_fr_foot_pin.png); [urdf_slides/joint_fr_foot_pin.xml](urdf_slides/joint_fr_foot_pin.xml)

Caption: Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.

## Final page: exact rubric checklist

Available points are reproduced below. Proposed claims apply only after the linked slides are assembled. Maximum assignment grade100; final grading belongs to the instructor. Adjust page numbers after adding XML continuation slides.

| Points | Exact wording | Suggested page | Status | Proposed points |
|---:|---|---|---|---:|
| 5 | Title page correct and complete | 1 | Personal fields required | 0 |
| 5 | Slides nicely formatted (e.g. consistent fonts/sizes, aligned images/text) | All | Formatting required | 0 |
| 10 | posting some video of the simulated robot on discussion board (show screenshot, provide link) | Pending | Not posted | 0 |
| 10 | Screenshots of simulated robot | 2–3 | Ready | 10 |
| 10 | robot moving (frames + link to video) | 5 | Ready | 10 |
| 10 | Position of robot centroid determined and speed calculated | 6 | Ready | 10 |
| 10 | Plotted motor angles/speed/torque as function of time. | 7 | Ready | 10 |
| 10 | Mass/inertia properties included in URDF | 3,26–54 | Ready estimated | 10 |
| 10 | Contact/collision included in URDF | 3,26–54 | Ready proxy contacts | 10 |
| 10 | Joint limits included in URDF | 26–54 | Ready motor and model-specific passive travel limits | 10 |
| 10 | Sinusoidal gait used | 22 | Ready | 10 |
| 10 | Forward kinematics calculated | 8 | Ready | 10 |
| 10 | Inverse kinematics used in motion planning | 8 | Ready | 10 |
| 10 | Other locomotion patterns tried | 4,22 | Ready; corrected screening | 10 |
| 10 | Other goals tried (e.g. jumping) | Appendices T1–T2 | Ready: attempted and optimized turns; research only | 10 |
| 10 | Other environments tried (e.g. obstacles, wind) | 23 | Ready; tested, not guaranteed successful | 10 |
| 10 | Post video of your simulated robot on your online portfolio (include screenshot and link) | Pending | Not posted | 0 |

Only newly run corrected-model extras can support the listed claims; historical rigid-foot data are excluded. Add real discussion-board/portfolio screenshots and URLs only after posting. [Contact requirement](CONTACT_REQUIREMENT.txt): selected straight speed assumes ALL FOUR feet have sliding friction0.8. Different pad conditions require their own measured qualification; do not reuse results across model versions.


## Appendix T1: left/right turning research

Use `turning/turning_comparison.png`, `turning/RESULTS.md` and `turning/RESEARCH.md`. These twelve fixed-command comparisons are separate from forward-gait optimizer curves and are not hardware-qualified turning programs. Report signed yaw, body tilt, foot lift and failures, rather than claiming a calibrated turn angle. This supports the "Other goals tried" rubric as an attempted turning goal; assign your final PowerPoint page number after arranging slides.

The independent forward-gait audit is in `VALIDATION.md` and `validation/`.


## Appendix T2: optimized left/right turning

Use `turning/optimized/learning_curves.png`, `long_comparison.png` and `REPORT.md`. Then show each direction’s `validation/<direction>/video_30s/gait.mp4`, its frames and motor/centroid plots.96 optimizer evaluations plus4 baselines; two seeds, mean±populationSD. Long holdouts and friction trials are separate. Composite objective and yaw rate are different quantities. Report actual lift, drift/path, tilt, margin and failures. These are baked-forward research trajectories, not controller commands or hardware-qualified turns. Full exact-CAD audit status is explicit in REPORT.md. Supports “Other goals tried”; assign final slide page numbers after arranging the appendix.

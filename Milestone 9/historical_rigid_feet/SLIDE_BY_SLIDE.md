> **SUPERSEDED PHYSICS — HISTORICAL ONLY.** The physical feet freely hinge on pins. These archived trials modeled feet rigidly attached, so their speeds, optimized gaits, contact behavior and performance claims are not valid predictions of the physical robot. Do not use them as final assignment results. Corrected passive-foot-joint modeling and new trials are pending.

# Suggested slide sequence

## Page 1: Title

Assets: [images/cad_model_render.png](images/cad_model_render.png)

Caption / speaker note: Use all title fields in START_HERE.

## Page 2: CAD / simulation / physical comparison

Assets: [images/cad_model_render.png](images/cad_model_render.png); [front_only_movie_30s/frame_00.png](front_only_movie_30s/frame_00.png)

Caption / speaker note: Place CAD and MuJoCo images side by side. Add your own physical photo only if available.

## Page 3: Robot screenshots and contact model

Assets: [urdf_slides/complete_robot.png](urdf_slides/complete_robot.png)

Caption / speaker note: CAD-derived meshes; simplified collision proxies; estimated mass/inertia; μfront=.8, μrear=.1.

## Page 4: Hand-coded sinusoidal baseline

Assets: [hand_coded_sinusoidal_baseline/gait.mp4](hand_coded_sinusoidal_baseline/gait.mp4); [hand_coded_sinusoidal_baseline/motor_telemetry.png](hand_coded_sinusoidal_baseline/motor_telemetry.png)

Caption / speaker note: Read its own metrics.json. This unsuccessful baseline is not the final optimized gait; do not claim forward travel if speed is negative.

## Page 5: Verified front-only movement

Assets: [front_only_movie_30s/gait.mp4](front_only_movie_30s/gait.mp4); [front_only_movie_30s/frame_sequence.png](front_only_movie_30s/frame_sequence.png)

Caption / speaker note: 30-second MuJoCo movie; front pair cycles, rear support and arms fixed.

## Page 6: Centroid and speed

Assets: [front_only_verification_60s/centroid.png](front_only_verification_60s/centroid.png); [SPEED_CALCULATION.txt](SPEED_CALCULATION.txt)

Caption / speaker note: 60s run,5s settling:1.07302266m /54.998s=.0195102m/s.

## Page 7: Motor measurements

Assets: [front_only_verification_60s/motor_telemetry.png](front_only_verification_60s/motor_telemetry.png)

Caption / speaker note: Position radians, velocity rad/s, actuator torque Nm; time seconds. These are simulation measurements.

## Page 8: Mass and inertia

Assets: [images/mass_breakdown.png](images/mass_breakdown.png); [model/component_masses.json](model/component_masses.json)

Caption / speaker note: Estimated printed material/electronics masses; user battery mass. URDF contains mass and full inertia tensors.

## Page 9: Forward and inverse kinematics

Assets: [images/fk_ik_paths.png](images/fk_ik_paths.png); [FK_IK_EXPLANATION.txt](FK_IK_EXPLANATION.txt)

Caption / speaker note: CAD FK and IK used for front-foot stance/recovery planning. Target trajectories are not actual contact tracks.

## Page 10: Other patterns / environments

Assets: [extras/earlier_gait_obstacles/centroid.png](extras/earlier_gait_obstacles/centroid.png); [extras/earlier_gait_wind/centroid.png](extras/earlier_gait_wind/centroid.png)

Caption / speaker note: Earlier joint-space gait; show own metrics and disclose falls/negative speeds. Sinusoid, shaped joint-space and Cartesian patterns were tried.

## Page 11: Model assumptions and limitations

Assets: [friction_sensitivity/heatmap.png](friction_sensitivity/heatmap.png)

Caption / speaker note: Friction unknown;6V linear torque-speed envelope;1rad/s rate cap; no physical validation; user confirms edge pads.

## Page 12: Full URDF link: base

Assets: [urdf_slides/link_base.png](urdf_slides/link_base.png); [urdf_slides/link_base.xml](urdf_slides/link_base.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 13: Full URDF link: fl_upper

Assets: [urdf_slides/link_fl_upper.png](urdf_slides/link_fl_upper.png); [urdf_slides/link_fl_upper.xml](urdf_slides/link_fl_upper.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 14: Full URDF joint: fl_hip

Assets: [urdf_slides/joint_fl_hip.png](urdf_slides/joint_fl_hip.png); [urdf_slides/joint_fl_hip.xml](urdf_slides/joint_fl_hip.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 15: Full URDF link: fl_lower

Assets: [urdf_slides/link_fl_lower.png](urdf_slides/link_fl_lower.png); [urdf_slides/link_fl_lower.xml](urdf_slides/link_fl_lower.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 16: Full URDF joint: fl_knee

Assets: [urdf_slides/joint_fl_knee.png](urdf_slides/joint_fl_knee.png); [urdf_slides/joint_fl_knee.xml](urdf_slides/joint_fl_knee.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 17: Full URDF link: rl_upper

Assets: [urdf_slides/link_rl_upper.png](urdf_slides/link_rl_upper.png); [urdf_slides/link_rl_upper.xml](urdf_slides/link_rl_upper.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 18: Full URDF joint: rl_hip

Assets: [urdf_slides/joint_rl_hip.png](urdf_slides/joint_rl_hip.png); [urdf_slides/joint_rl_hip.xml](urdf_slides/joint_rl_hip.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 19: Full URDF link: rl_lower

Assets: [urdf_slides/link_rl_lower.png](urdf_slides/link_rl_lower.png); [urdf_slides/link_rl_lower.xml](urdf_slides/link_rl_lower.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 20: Full URDF joint: rl_knee

Assets: [urdf_slides/joint_rl_knee.png](urdf_slides/joint_rl_knee.png); [urdf_slides/joint_rl_knee.xml](urdf_slides/joint_rl_knee.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 21: Full URDF link: rr_upper

Assets: [urdf_slides/link_rr_upper.png](urdf_slides/link_rr_upper.png); [urdf_slides/link_rr_upper.xml](urdf_slides/link_rr_upper.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 22: Full URDF joint: rr_hip

Assets: [urdf_slides/joint_rr_hip.png](urdf_slides/joint_rr_hip.png); [urdf_slides/joint_rr_hip.xml](urdf_slides/joint_rr_hip.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 23: Full URDF link: rr_lower

Assets: [urdf_slides/link_rr_lower.png](urdf_slides/link_rr_lower.png); [urdf_slides/link_rr_lower.xml](urdf_slides/link_rr_lower.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 24: Full URDF joint: rr_knee

Assets: [urdf_slides/joint_rr_knee.png](urdf_slides/joint_rr_knee.png); [urdf_slides/joint_rr_knee.xml](urdf_slides/joint_rr_knee.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 25: Full URDF link: fr_upper

Assets: [urdf_slides/link_fr_upper.png](urdf_slides/link_fr_upper.png); [urdf_slides/link_fr_upper.xml](urdf_slides/link_fr_upper.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 26: Full URDF joint: fr_hip

Assets: [urdf_slides/joint_fr_hip.png](urdf_slides/joint_fr_hip.png); [urdf_slides/joint_fr_hip.xml](urdf_slides/joint_fr_hip.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 27: Full URDF link: fr_lower

Assets: [urdf_slides/link_fr_lower.png](urdf_slides/link_fr_lower.png); [urdf_slides/link_fr_lower.xml](urdf_slides/link_fr_lower.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 28: Full URDF joint: fr_knee

Assets: [urdf_slides/joint_fr_knee.png](urdf_slides/joint_fr_knee.png); [urdf_slides/joint_fr_knee.xml](urdf_slides/joint_fr_knee.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 29: Full URDF link: arm_upper

Assets: [urdf_slides/link_arm_upper.png](urdf_slides/link_arm_upper.png); [urdf_slides/link_arm_upper.xml](urdf_slides/link_arm_upper.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 30: Full URDF joint: arm_l

Assets: [urdf_slides/joint_arm_l.png](urdf_slides/joint_arm_l.png); [urdf_slides/joint_arm_l.xml](urdf_slides/joint_arm_l.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 31: Full URDF link: arm_lower

Assets: [urdf_slides/link_arm_lower.png](urdf_slides/link_arm_lower.png); [urdf_slides/link_arm_lower.xml](urdf_slides/link_arm_lower.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Page 32: Full URDF joint: arm_r

Assets: [urdf_slides/joint_arm_r.png](urdf_slides/joint_arm_r.png); [urdf_slides/joint_arm_r.xml](urdf_slides/joint_arm_r.xml)

Caption / speaker note: Paste the complete XML beside the highlighted part. For long base-link XML, continue on additional slides without omitting lines; update later page numbers.

## Final page: rubric claim checklist

The wording and point values below reproduce the supplied rubric. These are available categories, not awarded points. The assignment caps the grade at100; do not sum all available categories as an earned score. Confirm each claim after assembling slides and replace suggested pages if you insert continuation slides.

| Points | Exact rubric wording | Suggested pages | Evidence status |
|---:|---|---|---|
| 5 | Title page correct and complete | 1 | Fill personal fields |
| 5 | Slides nicely formatted (e.g. consistent fonts/sizes, aligned images/text) | All | Apply formatting |
| 10 | posting some video of the simulated robot on discussion board (show screenshot, provide link) | Pending | Not posted |
| 10 | Screenshots of simulated robot | 2–3 | Ready |
| 10 | robot moving (frames + link to video) | 4–5 | Ready; add video link after publishing |
| 10 | Position of robot centroid determined and speed calculated | 6 | Ready |
| 10 | Plotted motor angles/speed/torque as function of time. | 7 | Ready |
| 10 | Mass/inertia properties included in URDF | 8 + URDF appendix | Ready; estimated |
| 10 | Contact/collision included in URDF | 3 + URDF appendix | Ready |
| 10 | Joint limits included in URDF | URDF appendix | Ready; assumed hardware bounds |
| 10 | Sinusoidal gait used | 4 | Ready; baseline |
| 10 | Forward kinematics calculated | 9 | Ready |
| 10 | Inverse kinematics used in motion planning | 9 | Ready |
| 10 | Other locomotion patterns tried | 4–5,10 | Ready |
| 10 | Other goals tried (e.g. jumping) | Not attempted | No claim |
| 10 | Other environments tried (e.g. obstacles, wind) | 10 | Ready; earlier gait |
| 10 | Post video of your simulated robot on your online portfolio (include screenshot and link) | Pending | Not posted |

## Items only you can finish

- Add personal/title/submission/grace-hour fields.
- Add physical robot photo if available.
- Post your video to the discussion board and/or online portfolio, then insert real URLs and screenshots. No posts have been made.
- Optional other goals (jumping/turning) are not supplied as verified experiments; claim no points for unperformed work.
- Add any later verified four-leg results as a separately labeled section, preserving this front-only evidence.

REAR-FOOT ORIENTATION UNDER REVIEW: The rear feet appear inverted in the v2 video. The 2.510 cm/s figure is an existing simulation measurement, not a validated prediction for the physical robot. Presentation recommendations are provisional until the foot geometry/orientation is checked and any corrected model receives new long-duration verification. Original v2 telemetry and videos are preserved; do not relabel them as corrected-orientation results.

# Slide-by-slide assembly guide

## Page 1: Required title

Assets: [images/cad_appearance.png](images/cad_appearance.png)

Caption: Add personal/submission/grace fields; no fabricated data.

## Page 2: CAD and corrected simulation

Assets: [images/cad_simulation_comparison.png](images/cad_simulation_comparison.png)

Caption: CAD appearance beside MuJoCo model; add physical photo if available.

## Page 3: Passive-foot physics

Assets: [MODEL_ASSUMPTIONS.md](MODEL_ASSUMPTIONS.md); [images/link_mass_breakdown.png](images/link_mass_breakdown.png); [images/passive_foot_motion.png](images/passive_foot_motion.png)

Caption: 15links,14hinges,10actuators. Four unactuated continuous foot pins; observed angle ranges are not mechanical limits. Mass/inertia reassigned without double counting.

## Page 4: Hand-coded gait baseline

Assets: [baseline_60s/centroid.png](baseline_60s/centroid.png); [baseline_60s/motor_telemetry.png](baseline_60s/motor_telemetry.png)

Caption: Four-leg Cartesian crawl; all8leg motors cycle; arms fixed. Read baseline metrics, not finalist speed.

## Page 5: Movement video and sequence

Assets: [selected_movie/gait.mp4](selected_movie/gait.mp4); [selected_movie/frame_sequence.png](selected_movie/frame_sequence.png)

Caption: 30s corrected-model movie when supplied; otherwise movie pending.

## Page 6: Centroid and speed

Assets: [selected_60s/centroid.png](selected_60s/centroid.png); [SPEED_CALCULATION.txt](SPEED_CALCULATION.txt)

Caption: 0.0251008m/s = 2.51008cm/s; full-body COM, separate from cycle-aligned base speed.

## Page 7: Motor traces

Assets: [selected_60s/motor_telemetry.png](selected_60s/motor_telemetry.png)

Caption: Angles rad, velocities rad/s, torques Nm;6V torque-speed envelope,1rad/s target slew.

## Page 8: Forward/inverse kinematics

Assets: [images/fk_ik_pin_paths.png](images/fk_ik_pin_paths.png); [FK_IK.txt](FK_IK.txt)

Caption: FK/IK targets foot-pin centers. Freely rotating feet change sole/centroid orientation; do not call these foot-centroid trajectories.

## Page 9: Random/hill-climber/CEM learning curves

Assets: [optimization/learning_curves.png](optimization/learning_curves.png)

Caption: Three seeds per method; same8-evaluation budget,18s/3ssettle. Curves show best upright forward component, not automatic long straight qualification.

## Page 10: Model limitations and verification

Assets: [selected_60s/metrics.json](selected_60s/metrics.json)

Caption: Show measured heading,lateral drift,actual joint margins and falls. Contact coefficients and pin damping remain assumptions.

## Page 11: Contact requirement: existing rear pads fail direction

Assets: [extras/existing_low_drag_rear/centroid.png](extras/existing_low_drag_rear/centroid.png); [extras/existing_low_drag_rear/gait.mp4](extras/existing_low_drag_rear/gait.mp4)

Caption: Same gait with front μ=.8,rear μ=.1. This is a failed heading comparison, not a recommended straight gait. The selected result assumes μ=.8 on ALL feet.

## Page 12: Final gait selection: separate local refinement

Assets: [optimization/local_refinement_curve.png](optimization/local_refinement_curve.png); [optimization/FINAL_REPORT.md](optimization/FINAL_REPORT.md)

Caption: The final gait was selected after additional local refinement and30/60s verification. Do not attribute this final speed directly to the equal-budget random/hill-climber/CEM comparison. All4 feet require assumedμ=.8.

## Page 13: Hand-coded sinusoidal comparison

Assets: [extras/sinusoidal/motor_telemetry.png](extras/sinusoidal/motor_telemetry.png); [extras/sinusoidal/centroid.png](extras/sinusoidal/centroid.png)

Caption: Four legs use joint-space sinusoids; distinct from IK crawl. Measured COM speed -1.2065 cm/s: backward, upright. This comparison has measured plots, not a separate movie.

## Page 14: Wind and obstacle experiments

Assets: [extras/wind/centroid.png](extras/wind/centroid.png); [extras/obstacle/centroid.png](extras/obstacle/centroid.png)

Caption: Same selected gait and corrected model. Wind COM2.4511 cm/s; obstacle COM1.1205 cm/s, both upright. An obstacle placed in the scene is not proof of encounter or traversal.

## Page 15: Disabled front-left knee

Assets: [extras/disabled_fl_knee/motor_telemetry.png](extras/disabled_fl_knee/motor_telemetry.png); [extras/disabled_fl_knee/centroid.png](extras/disabled_fl_knee/centroid.png)

Caption: Disabled front-left knee: COM -0.0566 cm/s, fell, final yaw -25.818 degrees. This is a failed damage trial, not successful robustness.

## Page 16: Matched multi-objective comparison

Assets: [extras/multiobjective_comparison.png](extras/multiobjective_comparison.png); [extras/multiobjective_comparison.json](extras/multiobjective_comparison.json)

Caption: Two8-evaluation hill climbs with seed4: speed objective versus energy/impact penalties.30s verification. Both searches selected the same candidate; no energy/impact improvement was found. Mechanical work is not electrical consumption; single-seed comparison is not statistical superiority.

## Page 17: Full URDF link: base

Assets: [urdf_slides/link_base.png](urdf_slides/link_base.png); [urdf_slides/link_base.xml](urdf_slides/link_base.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 18: Full URDF link: fl_upper

Assets: [urdf_slides/link_fl_upper.png](urdf_slides/link_fl_upper.png); [urdf_slides/link_fl_upper.xml](urdf_slides/link_fl_upper.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 19: Full URDF joint: fl_hip

Assets: [urdf_slides/joint_fl_hip.png](urdf_slides/joint_fl_hip.png); [urdf_slides/joint_fl_hip.xml](urdf_slides/joint_fl_hip.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 20: Full URDF link: fl_lower

Assets: [urdf_slides/link_fl_lower.png](urdf_slides/link_fl_lower.png); [urdf_slides/link_fl_lower.xml](urdf_slides/link_fl_lower.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 21: Full URDF joint: fl_knee

Assets: [urdf_slides/joint_fl_knee.png](urdf_slides/joint_fl_knee.png); [urdf_slides/joint_fl_knee.xml](urdf_slides/joint_fl_knee.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 22: Full URDF link: rl_upper

Assets: [urdf_slides/link_rl_upper.png](urdf_slides/link_rl_upper.png); [urdf_slides/link_rl_upper.xml](urdf_slides/link_rl_upper.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 23: Full URDF joint: rl_hip

Assets: [urdf_slides/joint_rl_hip.png](urdf_slides/joint_rl_hip.png); [urdf_slides/joint_rl_hip.xml](urdf_slides/joint_rl_hip.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 24: Full URDF link: rl_lower

Assets: [urdf_slides/link_rl_lower.png](urdf_slides/link_rl_lower.png); [urdf_slides/link_rl_lower.xml](urdf_slides/link_rl_lower.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 25: Full URDF joint: rl_knee

Assets: [urdf_slides/joint_rl_knee.png](urdf_slides/joint_rl_knee.png); [urdf_slides/joint_rl_knee.xml](urdf_slides/joint_rl_knee.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 26: Full URDF link: rr_upper

Assets: [urdf_slides/link_rr_upper.png](urdf_slides/link_rr_upper.png); [urdf_slides/link_rr_upper.xml](urdf_slides/link_rr_upper.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 27: Full URDF joint: rr_hip

Assets: [urdf_slides/joint_rr_hip.png](urdf_slides/joint_rr_hip.png); [urdf_slides/joint_rr_hip.xml](urdf_slides/joint_rr_hip.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 28: Full URDF link: rr_lower

Assets: [urdf_slides/link_rr_lower.png](urdf_slides/link_rr_lower.png); [urdf_slides/link_rr_lower.xml](urdf_slides/link_rr_lower.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 29: Full URDF joint: rr_knee

Assets: [urdf_slides/joint_rr_knee.png](urdf_slides/joint_rr_knee.png); [urdf_slides/joint_rr_knee.xml](urdf_slides/joint_rr_knee.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 30: Full URDF link: fr_upper

Assets: [urdf_slides/link_fr_upper.png](urdf_slides/link_fr_upper.png); [urdf_slides/link_fr_upper.xml](urdf_slides/link_fr_upper.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 31: Full URDF joint: fr_hip

Assets: [urdf_slides/joint_fr_hip.png](urdf_slides/joint_fr_hip.png); [urdf_slides/joint_fr_hip.xml](urdf_slides/joint_fr_hip.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 32: Full URDF link: fr_lower

Assets: [urdf_slides/link_fr_lower.png](urdf_slides/link_fr_lower.png); [urdf_slides/link_fr_lower.xml](urdf_slides/link_fr_lower.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 33: Full URDF joint: fr_knee

Assets: [urdf_slides/joint_fr_knee.png](urdf_slides/joint_fr_knee.png); [urdf_slides/joint_fr_knee.xml](urdf_slides/joint_fr_knee.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 34: Full URDF link: arm_upper

Assets: [urdf_slides/link_arm_upper.png](urdf_slides/link_arm_upper.png); [urdf_slides/link_arm_upper.xml](urdf_slides/link_arm_upper.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 35: Full URDF joint: arm_l

Assets: [urdf_slides/joint_arm_l.png](urdf_slides/joint_arm_l.png); [urdf_slides/joint_arm_l.xml](urdf_slides/joint_arm_l.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 36: Full URDF link: arm_lower

Assets: [urdf_slides/link_arm_lower.png](urdf_slides/link_arm_lower.png); [urdf_slides/link_arm_lower.xml](urdf_slides/link_arm_lower.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 37: Full URDF joint: arm_r

Assets: [urdf_slides/joint_arm_r.png](urdf_slides/joint_arm_r.png); [urdf_slides/joint_arm_r.xml](urdf_slides/joint_arm_r.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 38: Full URDF link: fl_pad

Assets: [urdf_slides/link_fl_pad.png](urdf_slides/link_fl_pad.png); [urdf_slides/link_fl_pad.xml](urdf_slides/link_fl_pad.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 39: Full URDF joint: fl_foot_pin

Assets: [urdf_slides/joint_fl_foot_pin.png](urdf_slides/joint_fl_foot_pin.png); [urdf_slides/joint_fl_foot_pin.xml](urdf_slides/joint_fl_foot_pin.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 40: Full URDF link: rl_pad

Assets: [urdf_slides/link_rl_pad.png](urdf_slides/link_rl_pad.png); [urdf_slides/link_rl_pad.xml](urdf_slides/link_rl_pad.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 41: Full URDF joint: rl_foot_pin

Assets: [urdf_slides/joint_rl_foot_pin.png](urdf_slides/joint_rl_foot_pin.png); [urdf_slides/joint_rl_foot_pin.xml](urdf_slides/joint_rl_foot_pin.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 42: Full URDF link: rr_pad

Assets: [urdf_slides/link_rr_pad.png](urdf_slides/link_rr_pad.png); [urdf_slides/link_rr_pad.xml](urdf_slides/link_rr_pad.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 43: Full URDF joint: rr_foot_pin

Assets: [urdf_slides/joint_rr_foot_pin.png](urdf_slides/joint_rr_foot_pin.png); [urdf_slides/joint_rr_foot_pin.xml](urdf_slides/joint_rr_foot_pin.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 44: Full URDF link: fr_pad

Assets: [urdf_slides/link_fr_pad.png](urdf_slides/link_fr_pad.png); [urdf_slides/link_fr_pad.xml](urdf_slides/link_fr_pad.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

## Page 45: Full URDF joint: fr_foot_pin

Assets: [urdf_slides/joint_fr_foot_pin.png](urdf_slides/joint_fr_foot_pin.png); [urdf_slides/joint_fr_foot_pin.xml](urdf_slides/joint_fr_foot_pin.xml)

Caption: Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.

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
| 10 | Mass/inertia properties included in URDF | 3,17–45 | Ready estimated | 10 |
| 10 | Contact/collision included in URDF | 3,17–45 | Ready proxy contacts | 10 |
| 10 | Joint limits included in URDF | 17–45 | Ready motor limits; passive hinges continuous | 10 |
| 10 | Sinusoidal gait used | 13 | Ready | 10 |
| 10 | Forward kinematics calculated | 8 | Ready | 10 |
| 10 | Inverse kinematics used in motion planning | 8 | Ready | 10 |
| 10 | Other locomotion patterns tried | 4,9 | Ready; corrected screening | 10 |
| 10 | Other goals tried (e.g. jumping) | Not attempted | No claim | 0 |
| 10 | Other environments tried (e.g. obstacles, wind) | 14 | Ready; tested, not guaranteed successful | 10 |
| 10 | Post video of your simulated robot on your online portfolio (include screenshot and link) | Pending | Not posted | 0 |

Only newly run corrected-model extras can support the listed claims; historical rigid-foot data are excluded. Add real discussion-board/portfolio screenshots and URLs only after posting. [Contact requirement](CONTACT_REQUIREMENT.txt): selected straight speed assumes ALL FOUR feet have sliding friction0.8. Existing low-drag rear pads are a different tested condition that fails heading qualification.

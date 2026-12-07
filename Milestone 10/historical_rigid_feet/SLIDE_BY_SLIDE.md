> **SUPERSEDED PHYSICS — HISTORICAL ONLY.** The physical feet freely hinge on pins. These archived trials modeled feet rigidly attached, so their speeds, optimized gaits, contact behavior and performance claims are not valid predictions of the physical robot. Do not use them as final assignment results. Corrected passive-foot-joint modeling and new trials are pending.

# Suggested slide sequence

## Page 1: Title

Assets: [images/cad_model_render.png](images/cad_model_render.png)

Caption / speaker note: Use all required title fields from START_HERE.

## Page 2: Fastest verified front-only movie

Assets: [front_only_movie_30s/gait.mp4](front_only_movie_30s/gait.mp4); [front_only_movie_30s/frame_sequence.png](front_only_movie_30s/frame_sequence.png)

Caption / speaker note: Front propulsion only; separate30s movie from60s verification.

## Page 3: Speed in cm/sec

Assets: [front_only_verification_60s/centroid.png](front_only_verification_60s/centroid.png); [SPEED_CALCULATION.txt](SPEED_CALCULATION.txt)

Caption / speaker note: Whole-body COM1.95102cm/s; complete-cycle body1.96361cm/s.60s trial,5s settling.

## Page 4: Random search learning curve

Assets: [optimization/learning_curves.png](optimization/learning_curves.png)

Caption / speaker note: Left panel:12 evaluations×3seeds;30s trials/3s settling; forward component, not straight-qualified speed.

## Page 5: Hill climber learning curve

Assets: [optimization/learning_curves.png](optimization/learning_curves.png)

Caption / speaker note: Middle panel; identical budget and model/contact assumptions.

## Page 6: Other method: CEM

Assets: [optimization/learning_curves.png](optimization/learning_curves.png)

Caption / speaker note: Right panel: cross-entropy method; identical budget. CEM is the additional method, not GA/RL.

## Page 7: Multiple runs and qualification

Assets: [optimization/study_manifest.json](optimization/study_manifest.json); [optimization/verification_summary.json](optimization/verification_summary.json)

Caption / speaker note: Mean±standard deviation across3seeds. Eight search parameters; invalid IK counts against budget. None of top3 passed final long gates; final support posture was refined separately.

## Page 8: Motor position/speed/torque

Assets: [front_only_verification_60s/motor_telemetry.png](front_only_verification_60s/motor_telemetry.png)

Caption / speaker note: Radians,rad/s,Nm versus seconds;6V envelope and1rad/s target slew.

## Page 9: Multi-objective comparison

Assets: [extras/multiobjective/comparison.png](extras/multiobjective/comparison.png); [extras/multiobjective/comparison.json](extras/multiobjective/comparison.json)

Caption / speaker note: Earlier shaped joint-space family, speed-only versus energy/impact objective. Report measured outcomes, not finalist efficiency improvement.

## Page 10: Other environments and damage

Assets: [extras/earlier_gait_obstacles/centroid.png](extras/earlier_gait_obstacles/centroid.png); [extras/earlier_gait_wind/centroid.png](extras/earlier_gait_wind/centroid.png); [extras/earlier_gait_damaged_front_knee/centroid.png](extras/earlier_gait_damaged_front_knee/centroid.png)

Caption / speaker note: Earlier gait, not finalist; read exact metrics and environment/disabled_motor fields.

## Page 11: Finalist friction sensitivity

Assets: [friction_sensitivity/heatmap.png](friction_sensitivity/heatmap.png)

Caption / speaker note: 9 fixed-gait cases,30s/5s settle;all upright/forward,8/9 straight+margin gates;unknown friction assumptions.

## Page 12: Final verification and limitations

Assets: [verification/independent_certification.json](verification/independent_certification.json)

Caption / speaker note: No falls;endpoint heading≤15°,max≤20°,lateral≤max(.02m,.2dx),actual joint margin≥.02rad. No physical validation.

## Final page: rubric claim checklist

The wording and point values below reproduce the supplied rubric. These are available categories, not awarded points. The assignment caps the grade at100; do not sum all available categories as an earned score. Confirm each claim after assembling slides and replace suggested pages if you insert continuation slides.

| Points | Exact rubric wording | Suggested pages | Evidence status |
|---:|---|---|---|
| 5 | Title page correct and complete | 1 | Fill personal fields |
| 5 | Slides nicely formatted (e.g. consistent fonts/sizes, aligned images/text) | All | Apply formatting |
| 10 | robot moving (frames + link to video) | 2–3 | Ready; add video link after publishing |
| 10 | Learning curve (best speed as function of iteration) – Random search | 4 | Ready |
| 10 | Learning curve (best speed as function of iteration) – Hill climber | 5 | Ready |
| 10 | Learning curve (best speed as function of iteration) – Other (e.g. GA, RL) | 6 | Ready (CEM) |
| 10 | Learning curve error bars show from multiple runs | 7 | Ready;3seeds |
| 10 | plots of motor speed/position/torques | 8 | Ready |
| 10 | Multi-objective optimizations (maximize energy efficiency, minimize impact) | 9 | Ready; earlier family |
| 10 | Other goals tried (e.g. jumping, turning) | Not attempted | No claim |
| 10 | Other environments tried (e.g. obstacles, wind) | 10–11 | Ready; separate conditions |
| 10 | Other damage scenarios (e.g. motor disabled) | 10 | Ready; earlier gait |
| 10 | post video of your optimized robot gait on your online portfolio (include screenshot and link) | Pending | Not posted |

## Items only you can finish

- Add personal/title/submission/grace-hour fields.
- Add physical robot photo if available.
- Post your video to the discussion board and/or online portfolio, then insert real URLs and screenshots. No posts have been made.
- Optional other goals (jumping/turning) are not supplied as verified experiments; claim no points for unperformed work.
- Add any later verified four-leg results as a separately labeled section, preserving this front-only evidence.

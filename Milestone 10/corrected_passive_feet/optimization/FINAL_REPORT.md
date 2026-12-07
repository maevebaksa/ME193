# Corrected bracket-limited four-leg propulsion

Model me193-cad-bracket-v3: four gravity-stabilized feet, with actual STEP-derived bracket interference stops. Ten motors remain; no foot actuators or orientation controller. All soles start facing down and remain non-inverted throughout settling and motion.

| Trial | COM cm/s | Cycle-aligned base cm/s | Final yaw deg | Maximum yaw deg | Active joint margin rad |
|---|---:|---:|---:|---:|---:|
| 30s | 4.6895 | 4.7473 | -5.340 | 5.870 | 0.06609 |
| 60s | 4.6788 | 4.7002 | -0.775 | 5.944 | 0.06608 |

Required target slew: 3 rad/s. The 6 V torque-speed envelope is unchanged. All-foot sliding friction 0.8 is an unmeasured assumption representing grippy front AND rear pads. The gait is not a slippery-rear recommendation.

Measured whole-robot COM forward displacement 2.573265 m over 54.998000 s gives 0.04678833 m/s. Lateral displacement -0.307802 m remains within the stated direction gate.

This is four-leg crawl/propulsion with substantial loaded sliding, not a claim of full clearance walking. The planned IK endpoints are ankle pins, not freely rotating sole centroids. Actual contact loading is recorded at every physics step.

| Foot | Fraction below 0.1 N ground load | Maximum sole tilt deg | Foot actuator torque Nm |
|---|---:|---:|---:|
| FL | 1.545% | 2.577 | 0.000000 |
| FR | 1.215% | 2.281 | 0.000000 |
| BL | 1.309% | 2.910 | 0.000000 |
| BR | 3.735% | 2.197 | 0.000000 |

Search evidence separates 72 equal-budget random/hill/CEM evaluations from 12 mechanistic screens, 24 local refinements and paired target-slew tests plus 12 timing refinements. Compact trot attempts moved backward and were rejected. Candidates violating actual active-joint margin were rejected even when faster. This is the fastest verified candidate tested, not a global optimum or measured hardware speed. Exact parameters and source directories are in final_selection.json.

See docs/cad-foot-stops.md and artifacts/cad_foot_clearance for exact collision scans and independent verification. Earlier v2 feet could flip because bracket interference was absent; its results are historical.

Independent 60-second replay reproduced the speed and found zero active-joint stop steps, zero passive-bracket stop steps, and zero actuator torque on all feet. Maximum sole tilt stayed below 2.911 degrees. This confirms gravity and contact dynamics maintained orientation; the simulation did not need the bracket stops to produce the winning motion.

The random-search learning curve uses all three seeds with zero denoting no qualified candidate yet. Its source is qualified_learning_histories.json; this convention avoids silently dropping unsuccessful seeds. Matched target-rate comparisons use two separately labeled trajectories in target_slew_comparison.png.

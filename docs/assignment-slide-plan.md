> **Superseded rigid-foot study.** These results use the earlier fixed-foot model and do not predict the physical robot with freely pinned feet. Use [the corrected model](passive-feet-model.md), [Milestone 9](../Milestone%209/START_HERE.md), and [Milestone 10](../Milestone%2010/START_HERE.md) for current assignment evidence. Old data is retained only for reproducibility; do not present its speeds as corrected-model results.

# Suggested PowerPoint assembly plan

These are suggested slide numbers for the decks you are making, not a claim that a finished presentation or submission exists. Replace page references if you change the order. Use the final long-run comparison rather than the earlier short-trial winners: some short positive results became backward drift in longer tests.

## Assignment 9

| Suggested slide | Content and evidence |
|---|---|
| 1 | Required course/semester/title, names, IDs, submission time, grace hours; `artifacts/cad_runs/slide_assets/robot_render.png` |
| 2 | CAD/simulation comparison: `cad_sim_comparison.png`; add your physical photograph if available |
| 3 | Mass budget chart, assumptions and sourced component table: `docs/cad-mass-report.md` |
| 4 | Actual CAD joint coordinates, forward/inverse kinematics; `me193/cad/kinematics.py` and validation results |
| 5 | Hand-coded sinusoidal motion: baseline video and frame sequence |
| 6 | Mass-weighted centroid, signed displacement and speed in m/s; show measured interval from metrics |
| 7 | Joint angle, angular velocity and actuator torque plots |
| 8 | Alternating/synchronized strokes and pad friction comparisons, including failed trials |
| 9 | Wind/obstacle experiments; distinguish adding an obstacle from successfully crossing it |
| 10 | Model limitations: estimated print mass, rigid TPE representation, unknown real friction and calibration |
| 11 | URDF root/global definitions: `urdf_globals.xml` |
| 12–22 | One slide per link: full corresponding XML and highlighted part image from `urdf_index.json` |
| 23–32 | One slide per joint: full corresponding XML and highlighted joint/child image |
| 33 | Rubric checklist with final slide numbers and requested points |

The full URDF is `models/cad/robot.urdf`. The per-part assets preserve the complete link/joint XML; include global definitions as well. Full inertias, collisions and assumed travel limits are explicit. A frame collection alone does not replace the requested video.

## Assignment 10

| Suggested slide | Content and evidence |
|---|---|
| 1 | Required title and personal/submission details |
| 2 | Robot model, 6 V actuator assumptions, grippy front/slippery rear scenario, front-only actuation |
| 3 | Random search, hill climber and CEM methods, parameter bounds and equal evaluation budgets |
| 4 | Three-seed learning curves with mean and standard deviation; identify the optimized speed metric |
| 5 | Long-run finalist comparison; explain why short-run winners were rejected |
| 6 | Best verified gait movie and frame sequence |
| 7 | Speed in cm/s and m/s, centroid displacement, complete-cycle measurement, body displacement |
| 8 | Position/speed/torque plots and energy/contact-force measurements |
| 9 | Matched multiobjective experiment; current recorded penalties selected the same candidate, not an improvement |
| 10 | Environment/damage tests and physical transfer limitations |
| 11 | Rubric checklist and final slide numbers |

## Rubric accounting

List the rubric exactly in your final slides and cite the relevant evidence. The following are potential evidence-supported items, not awarded points.

| Rubric | Nominal points | Evidence / completion requirement |
|---|---:|---|
| Correct title page | 5 | You supply all required personal/submission details |
| Consistent formatting | 5 | Assess the finished PowerPoint |
| Simulation screenshots | 10 | CAD-derived renders and highlighted parts |
| Robot moving, frames and video | 10 | Use the final verified movie and signed motion measurements |
| Centroid and speed | 10 | Actual trial metrics and centroid plot |
| Motor angle/speed/torque | 10 | Recorded telemetry and plots |
| Mass/inertia | 10 | CAD-derived URDF and mass provenance |
| Collision/contact | 10 | Explicit collision shapes and tested contacts |
| Joint limits | 10 | Explicit assumed limits; distinguish from measured hardware limits |
| Sinusoidal gait | 10 | Hand-coded baseline run |
| Forward kinematics | 10 | Actual CAD transforms, independent MuJoCo comparison |
| Inverse kinematics in planning | 10 | CAD IK trial and Cartesian paddle generator |
| Other locomotion patterns | 10 | Alternating/synchronized and Cartesian comparisons |
| Random-search curve | 10 | Recorded study learning curve |
| Hill-climber curve | 10 | Recorded study learning curve |
| Other optimizer curve | 10 | CEM learning curve |
| Multiple-run error bars | 10 | Three seeds, standard-deviation bands |
| Multiobjective optimization | 10 | Matched speed/energy/contact objective experiment; report its null result |
| Other environments | 10 | Actual wind/obstacle trial records; no unsupported traversal claim |
| Damage scenarios | 10 | Disabled front-left knee trial |
| Other goals, e.g. jumping | 10 | Not claimed without an actual experiment |
| Discussion-board video | 10 | You post it and supply the screenshot/link |
| Portfolio video | 10 | You post it and supply the screenshot/link |

Use only the items applicable to each assignment. The supplied rubric caps the grade at 100; do not sum the optional list into a promised grade. Discussion-board/portfolio posting and physical photos remain your submission tasks.

# Provisional MuJoCo results

These results describe the placeholder model in `models/robot.xml`, **not the final CAD robot or measured hardware**. Runs used MuJoCo 4.1.0, 4 ms integration, 50 Hz telemetry, one-second fixed-pose settling and positive-x whole-robot centroid displacement. The two main comparisons below both ran for 15 seconds with a 14-second measurement interval.

| Gait | Forward speed | Lateral drift | Fell? |
|---|---:|---:|---|
| Hand-coded sinusoidal trot | 0.21052 m/s = 21.052 cm/s | +0.9400 m | No |
| Selected optimized gait | **0.25080 m/s = 25.080 cm/s** | −0.0268 m | No |

The selected gait improved measured forward speed by about **19.1%** on this fixed simulation and interval, while substantially reducing lateral drift. The optimized trial moved its centroid 3.51118 m along x in 14 seconds. Its absolute mechanical work was 78.43 J versus baseline 60.48 J: speed improvement does not imply energy-efficiency improvement.

Use `best_long/gait.mp4` for the selected gait video, `best_long/metrics.json` for measurements, `best_long/motor_telemetry.png` for angle/speed/torque plots, and `slide_assets/best_long_sequence.png` for the frame sequence. The portable update is `optimization_long/best_gait.json`.

The longer study ran **324 trials**: random search, hill climbing and cross-entropy search, each with seeds 0/1/2 and 36 evaluations per seed. Training trials lasted 12 seconds; the winner was random-search seed 2, with 25.073 cm/s over the 11-second training interval. `optimization_long/learning_curves.png` shows mean ± standard deviation across all three seeds. Each seed tracks its monotonic maximum upright speed independently of penalized score. Early aggregate values remain blank until **all three seeds** have an upright candidate, so the contributing count never changes within the plotted mean. All candidate scores and parameters are preserved in the per-seed JSON records.

An earlier **216-trial short study** in `optimization/` is retained to demonstrate why validation duration matters. Its winner reached 29.052 cm/s over 5 measured seconds, but only 8.727 cm/s in a 14-second verification. Do not present that short speed as sustained performance; the later study is the recommended result.

Supplemental experiments include pace, bound, walk, Cartesian IK, wind, an obstacle and one disabled motor (`fl_knee`). These are completed trials, not all successful locomotion: inspect each metrics file for drift/falls/negative speed. The environment and damage runs use the **earlier short-study winner**, and must not be presented as robustness validation of the final selected gait. A separate 12-evaluation, single-seed hill climb with energy and impact penalties is saved in `multiobjective/study.json`.

`slide_assets/urdf_index.json` maps each full URDF link/joint snippet to a highlighted rendering for your own slides. `slide_assets/rubric_evidence.json` records available evidence and pending items. CAD/physical comparisons, discussion-board/portfolio postings, jumping/turning goals, title information, grace hours and final slide page numbers remain pending. No submission or grade is claimed.

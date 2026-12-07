# CAD-derived assignment evidence

This study uses the supplied STEP assembly converted to `models/cad/robot.xml` and `models/cad/robot.urdf`. It is separate from the earlier provisional-box robot. Physical masses, joint limits, friction and actuator behavior remain partly estimated; CAD-derived geometry is not hardware validation. The robot frame's positive X direction is the measured forward direction. The user is preparing the PowerPoint decks.

## Reproduce the study

From the repository root in PowerShell:

```powershell
$env:PYTHONPATH='.sim-deps;.'
python scripts/run_cad_study.py
python scripts/run_cad_study.py --out artifacts/cad_runs_sliding --scenario rear_sliding --posture-search --publish-dir gaits/cad/sliding --iterations 12
python scripts/run_cad_study.py --out artifacts/cad_runs_sustained --scenario rear_sliding --posture-search --publish-dir gaits/cad/sustained --iterations 12 --duration 18 --settle 3 --verify-duration 30 --speed-metric phase_aligned_base_speed_m_s
```

On a configured Linux environment, install the simulation dependencies and invoke the same Python script without the PowerShell environment assignment. The script requires the real CAD model and profile; it does not substitute a provisional model if they are absent. Completed trials and seeded runs are reused only when the stored manifest matches the model/profile and study parameters. Use a new output directory when changing inputs. For a rerun after changing simulation/gait code, also use a new directory: the manifest does not currently compare Python source hashes.

Each study runs a hand-coded sinusoidal reference and six paddle screens: alternating/synchronized front strokes crossed with equal contact, rear sliding and rear low-drag contact assumptions. The primary study chooses the best penalized short screening result. The follow-up deliberately requires rear-sliding contact, and also searches front neutral angles and a constant rear support pose. Both retain all negative speeds and falls in their recorded results.

Random search, hill climbing and cross-entropy search each receive **12 evaluations per seed**, with seeds **0, 1, 2**: 108 optimization trials per study. Trials last 5 s with a 1 s settling period. The four basic search parameters are frequency 0.2–0.8 Hz, peak-to-peak front hip stroke 0.15–0.65 rad, recovery knee excursion 0.10–0.70 rad and stance duty factor 0.45–0.75. The posture follow-up adds common front hip neutral −0.15–0.25 rad, front knee neutral −0.25–0.35 rad, and fixed rear hip/knee positions −0.30–0.30 rad. Rear joints remain constant within each candidate; they do not locomote cyclically.

The objective is signed forward speed minus a fall penalty and lateral drift penalty. It is not a multi-objective energy optimization, although work and contact-force metrics are recorded. The trial winner is selected using the short training objective. The selected trajectory and sinusoidal baseline then receive **10 s longer-duration verification** with the same 1 s settling period. This longer interval is not used for candidate selection. It is a deterministic duration check, not independent hardware validation or statistical generalization testing. A second sinusoidal baseline uses the winner's contact coefficients so a change in friction assumptions is not confused with a change in gait.

The simulator uses the user-confirmed 6 V servo reference, a conservative symmetric linear torque-speed envelope and a 1 rad/s target slew cap for paddle commands. See `docs/component-mass-sources.md` and `docs/doggy-paddle.md`. The cap changes the realized target waveform; performance numbers describe that capped controller. Contact coefficients are exploratory, and pad priority is explicitly set above the floor to prevent the floor's friction mixing from hiding the rear setting.

## Slide-ready files

The initial result directory is `artifacts/cad_runs`; the first rear-sliding/posture follow-up is `artifacts/cad_runs_sliding`. Both short-search winners failed a subsequent sustained-motion check described below. `artifacts/cad_runs_sustained` uses longer trials and a phase-aligned base-displacement objective to address that failure.

| Evidence | File relative to either study directory | What it supports |
|---|---|---|
| Complete run conditions | `manifest.json` | Model/profile hashes, budgets, timing, 6 V and controller assumptions |
| Mode/contact comparison | `screening.json` and `screens/*/metrics.json` | Other locomotion patterns and contact scenarios actually tried |
| Learning curves | `optimization/learning_curves.png` | Separate random, hill-climber and CEM best-upright-speed curves, mean ± standard deviation over three seeds |
| Search records | `optimization/{method}_{seed}.json` | Parameters, actual speeds, falls and objective history for every evaluation |
| Sinusoidal reference movie | `baseline_long/gait.mp4` | CAD robot animated with a hand-coded sinusoidal front gait |
| Winner movie | `best_long/gait.mp4` | Longer-duration optimized trajectory, including unsuccessful motion if it occurs |
| Frame sequence | `best_long/frame_00.png` through `frame_05.png` | Six frames of the actual recorded trial |
| Speed and centroid | `best_long/metrics.json`, `best_long/centroid.png` | Signed mass-weighted centroid displacement and measured speed |
| Motor traces | `best_long/telemetry.csv`, `best_long/motor_telemetry.png` | Joint angle, angular speed and actuator torque versus time |
| Changed environments | `wind/metrics.json`, `obstacles/metrics.json` | Unretuned winner tested under wind and a fixed obstacle |
| Damage scenario | `damaged_front_knee/metrics.json` | Unretuned winner with the front-left knee actuator disabled |
| Data-only gait | `best_gait.json` | Exact portable trajectory; `hardware_validated` remains false |
| Summary | `summary.json` | Training winner, long baseline and long winner measurements without sign/fall filtering |
| Sustained verification | `sustained/metrics.json`, `sustained/telemetry.csv` | 30 s trial, 3 s settling, with base displacement and whole-cycle speed checks |

For Assignment 9, report speed in **m/s**; for Assignment 10, report **cm/s**. Both values are saved. Speed is `(centroid_end_x − centroid_start_x) / measured_interval_s` after settling; retain the measured interval rather than assuming it is exactly the requested duration. Positive means progress along robot/world +X. Negative means backward drift, and `fallen=true` excludes a claim of sustained upright locomotion.

The learning curves show the best upright speed seen by each seed, which need not be the same candidate as the best penalized objective. The shading is **standard deviation**, not a confidence interval. An absent aggregate curve point means at least one seed has not yet produced an upright candidate. Twelve evaluations is a modest demonstration budget, not evidence of convergence or a globally fastest gait.

## Sustained verification changed the conclusion

Both initial 5 s searches produced candidates that appeared to move forward in the 10 s verification movie, but drifted backward during a 30 s trial with 3 s settling. They are retained as failed experiments, not recommended forward gaits:

| Short-search candidate | 10 s whole-body COM speed | 30 s whole-body COM speed | 30 s phase-aligned base speed | Completed cycles | Fell? |
|---|---:|---:|---:|---:|---|
| Initial CEM seed 0; synchronized, rear low-drag | +0.103755 cm/s | −0.026126 cm/s | −0.028990 cm/s | 10 | No |
| Rear-sliding/posture hill climber seed 0 | +0.234122 cm/s | −0.105649 cm/s | −0.098389 cm/s | 17 | No |

Small whole-body COM displacements can include changing leg configuration and settling, so a positive short average is insufficient evidence of sustained locomotion. The follow-up in `cad_runs_sustained` uses 18 s training trials, 3 s settling and **phase-aligned base speed over complete gait cycles** as the optimization metric; its plots must be labeled as base speed rather than whole-body COM speed. It preserves the same three methods, three seeds and 12-evaluation budgets, then verifies the selected candidate for 30 s. The JSON records whole-body COM and base metrics separately; do not substitute one without stating which measure is plotted.

## Rubric claims and limits

Use the actual CAD/URDF rendering and per-link/per-joint assets exported by the evidence tool for model screenshots, complete URDF, inertial properties, collision shapes and joint limits. This study provides a sinusoidal reference, animated frame sequences and movies, centroid-based speed, motor plots, random/hill/CEM learning curves with three seeds, and exploratory environment/damage trials. The doggy-paddle stroke is shaped joint-space motion; it is not an inverse-kinematics demonstration. Do not cite the older provisional robot's planar IK as validation of the final CAD mechanism.

Discussion-board/portfolio posting, physical-robot photos, student names/IDs, submission time, grace-hour accounting, slide numbers and claimed points must be supplied in the finished decks. No external video post or grade is claimed by these scripts. Do not claim jumping, turning optimization, measured foot friction, hardware gait validation, or energy/impact multi-objective optimization unless separate evidence is actually produced.

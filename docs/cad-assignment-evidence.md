> **Superseded rigid-foot study.** These results use the earlier fixed-foot model and do not predict the physical robot with freely pinned feet. Use [the corrected model](passive-feet-model.md), [Milestone 9](../Milestone%209/START_HERE.md), and [Milestone 10](../Milestone%2010/START_HERE.md) for current assignment evidence. Old data is retained only for reproducibility; do not present its speeds as corrected-model results.

# CAD-derived assignment evidence

This study uses the supplied STEP assembly converted to `models/cad/robot.xml` and `models/cad/robot.urdf`. It is separate from the earlier provisional-box robot. Physical masses, joint limits, friction and actuator behavior remain partly estimated; CAD-derived geometry is not hardware validation. The robot frame's positive X direction is the measured forward direction. The user is preparing the PowerPoint decks.

## Reproduce the study

From the repository root in PowerShell:

```powershell
$env:PYTHONPATH='.sim-deps;.'
python scripts/run_cad_study.py
python scripts/run_cad_study.py --out artifacts/cad_runs_sliding --scenario rear_sliding --posture-search --publish-dir gaits/cad/sliding --iterations 12
python scripts/run_cad_study.py --out artifacts/cad_runs_sustained --scenario rear_sliding --posture-search --publish-dir gaits/cad/sustained --iterations 12 --duration 18 --settle 3 --verify-duration 30 --speed-metric phase_aligned_base_speed_m_s
python scripts/run_cad_study.py --out artifacts/cad_runs_sustained --verify-top3
```

On a configured Linux environment, install the simulation dependencies and invoke the same Python script without the PowerShell environment assignment. The script requires the real CAD model and profile; it does not substitute a provisional model if they are absent. Completed trials and seeded runs are reused only when the stored manifest matches the model/profile and study parameters. Use a new output directory when changing inputs. For a rerun after changing simulation/gait code, also use a new directory: the manifest does not currently compare Python source hashes.

Each study runs a hand-coded sinusoidal reference and six paddle screens: alternating/synchronized front strokes crossed with equal contact, rear sliding and rear low-drag contact assumptions. The primary study chooses the best penalized short screening result. The follow-up deliberately requires rear-sliding contact, and also searches front neutral angles and a constant rear support pose. Both retain all negative speeds and falls in their recorded results.

Random search, hill climbing and cross-entropy search each receive **12 evaluations per seed**, with seeds **0, 1, 2**: 108 optimization trials per study. Trials last 5 s with a 1 s settling period. The four basic search parameters are frequency 0.2–0.8 Hz, peak-to-peak front hip stroke 0.15–0.65 rad, recovery knee excursion 0.10–0.70 rad and stance duty factor 0.45–0.75. The posture follow-up adds common front hip neutral −0.15–0.25 rad, front knee neutral −0.25–0.35 rad, and fixed rear hip/knee positions −0.30–0.30 rad. Rear joints remain constant within each candidate; they do not locomote cyclically.

The objective is signed forward speed minus a fall penalty and lateral drift penalty. It is not a multi-objective energy optimization, although work and contact-force metrics are recorded. The trial winner is selected using the short training objective. The selected trajectory and sinusoidal baseline then receive **10 s longer-duration verification** with the same 1 s settling period. This longer interval is not used for candidate selection. It is a deterministic duration check, not independent hardware validation or statistical generalization testing. A second sinusoidal baseline uses the winner's contact coefficients so a change in friction assumptions is not confused with a change in gait.

The simulator uses the user-confirmed 6 V servo reference, a conservative symmetric linear torque-speed envelope and a 1 rad/s target slew cap for paddle commands. See `docs/component-mass-sources.md` and `docs/doggy-paddle.md`. The cap changes the realized target waveform; performance numbers describe that capped controller. Contact coefficients are exploratory, and pad priority is explicitly set above the floor to prevent the floor's friction mixing from hiding the rear setting.

The current contact model assigns those friction values to the **entire foot collision proxy, including its edges**. Some tucked-posture candidates contact an edge of the foot. Actual rubber-pad coverage is not established by that model. If only the underside has the high-friction material, these results must be rechecked with separate underside/edge contact surfaces before claiming that the gait matches the physical robot.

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

## Verified positive candidate from the sustained search

The top three unique parameter sets across all 108 evaluations of the sustained search were compared in the **same rear-sliding contact environment** over 30 s (3 s settling) and 60 s (5 s settling). Only the first candidate had positive whole-body COM and phase-aligned COM/base speed in both windows, while remaining upright:

| Training candidate | 30 s phase-aligned base speed | 60 s phase-aligned base speed | Both verification windows positive and upright? |
|---|---:|---:|---|
| Hill climber, seed 1, evaluation 9 | +0.09529 cm/s | **+0.03882 cm/s** | Yes |
| Hill climber, seed 1, evaluation 12 | −0.00196 cm/s | −0.00519 cm/s | No |
| CEM, seed 2, evaluation 8 | −0.00557 cm/s | −0.00843 cm/s | No |

For the verified candidate's 60 s trial, whole-body COM speed was **0.000246065 m/s = 0.0246065 cm/s**. Phase-aligned base speed was **0.000388233 m/s = 0.0388233 cm/s**, measured over 24 complete gait cycles. These different measures should not share an unlabeled “speed” value on a slide. The candidate is slow, but it passed the longer check that rejected the earlier apparent successes. This is the best verified candidate among these compared trials, not a proven global optimum.

The portable candidate is `gaits/cad/optimized-sustained.json`, ID `cad-paddle-sustained`; full comparisons are in `artifacts/cad_runs_sustained/top3/comparison.json`. The definitive 60 s traces are under `top3/rank_1_hillclimb_1_9/60s/`. That trial recorded approximately **36.91 J of absolute mechanical actuator work** over the measured interval and about **−0.76 mm lateral COM displacement**. Mechanical work is not electrical energy or battery consumption.

The verified motion uses synchronized front strokes at 0.453067 Hz, hip stroke 0.312089 rad, knee lift 0.201881 rad and stance fraction 0.505601. Front neutral hip/knee angles are +0.045583/+0.105241 rad. Both rear legs hold hip −0.141990 and knee −0.242050 rad throughout. Arms remain fixed. The contact scenario uses front sliding coefficient 0.8 and rear 0.25; these remain unmeasured assumptions. All profiles retain `hardware_validated=false`, and hardware calibration is still required before a physical trial.

## Cartesian gait refinement and contact sensitivity

The joint-space candidate above is a verified fallback. Subsequent work uses the actual CAD forward/inverse kinematics to generate a constant-height backward stance stroke and lifted forward recovery. Its rear joints are still fixed. The local Cartesian search holds a previously verified tucked posture constant and optimizes frequency, Cartesian stroke, toe lift and stance duty fraction:

```powershell
$env:PYTHONPATH='.sim-deps;.'
python scripts/run_cartesian_optimization.py
python scripts/run_cad_robustness.py --gait gaits/cad/optimized-cartesian.json --slew 1
```

The Cartesian study uses `artifacts/cad_cartesian/triangle_02.json` as its posture reference, front friction 0.8, rear friction 0.1, the same 6 V model, and a 1 rad/s target rate cap. Each of random search, hill climbing and CEM receives three seeds and twelve evaluations. Training lasts 18 s with 3 s settling and uses phase-aligned base speed. Search ranges are 0.15–0.50 Hz, stroke 0.02–0.06 m, lift 0.01–0.035 m and stance fraction 0.50–0.80. `bounds_preflight.json` records checks at all sixteen parameter-box corners. Any infeasible candidate is recorded with its parameters and error, counts against the evaluation budget, and receives no invented physical result or silently substituted gait.

Results go to `artifacts/cad_cartesian_optimization/`. The original posture-reference gait and three unique best-scoring training candidates receive matched 30 s and 60 s checks. The final choice must stay upright and have positive whole-body COM, phase-aligned COM and phase-aligned base speeds in both windows. The selected data-only gait is `gaits/cad/optimized-cartesian.json`; the summary identifies whether an optimized candidate actually beat the original reference. Its final movie is `best_video/gait.mp4`, with timestamps, centroid displacement and noncolliding world-distance markers. The three learning curves are in `optimization/learning_curves.png`.

The separate robustness script holds the finalist's trajectory, posture, mass, voltage and explicit rate cap fixed while crossing front sliding friction **0.6/0.8/1.0** with rear friction **0.05/0.1/0.25**. All nine cases run 30 s with 5 s settling. It records every result, including negative speeds and falls, under `artifacts/cad_robustness/`, with a CSV, JSON summary and `friction_sensitivity.png`. This is a sensitivity sweep of unmeasured contact assumptions, not nine independently tuned gaits or a probability/confidence interval for the real floor. The pad-edge coverage qualification above still applies.

## Rubric claims and limits

Use the actual CAD/URDF rendering and per-link/per-joint assets exported by the evidence tool for model screenshots, complete URDF, inertial properties, collision shapes and joint limits. This study provides a sinusoidal reference, animated frame sequences and movies, centroid-based speed, motor plots, random/hill/CEM learning curves with three seeds, and exploratory environment/damage trials. The doggy-paddle stroke is shaped joint-space motion; it is not an inverse-kinematics demonstration. Do not cite the older provisional robot's planar IK as validation of the final CAD mechanism.

Discussion-board/portfolio posting, physical-robot photos, student names/IDs, submission time, grace-hour accounting, slide numbers and claimed points must be supplied in the finished decks. No external video post or grade is claimed by these scripts. Do not claim jumping, turning optimization, measured foot friction, hardware gait validation, or energy/impact multi-objective optimization unless separate evidence is actually produced.

## Heading and lateral verification

Positive forward displacement alone does not establish straight locomotion. The first Cartesian search produced fast arcs: its published recommendation was withdrawn and preserved only as `artifacts/cad_cartesian_optimization/arc_candidate.json`. None of that study’s baseline/top-three candidates passed the new straight-path gate. For example, an early 60-second candidate moved approximately 0.709 m forward and −0.703 m sideways, rotating −84 degrees. These results must not be presented as usable straight-path speed.

Subsequent recommendations require both 30- and 60-second trials to remain upright, have positive whole-body and complete-cycle COM/base forward speeds, finish within 15 degrees of their initial heading, and have lateral displacement no greater than max(0.02 m, 20% of forward displacement). The balanced Cartesian search adds independent left/right stroke and contact-height parameters and penalties for heading and lateral velocity. Final certification also limits maximum heading error during the interval to 20 degrees; older traces lacking this metric are rerun before certification. These gates do not establish closed-loop path tracking.

The user confirmed pads cover foot contact edges. Thus edge coverage matches the current full-foot contact proxy; the numerical friction coefficients remain exploratory assumptions, not measurements.

The stored learning curves report the best upright *forward component* observed at each evaluation, averaged over seeds with standard-deviation bands. They are not curves of the best straight-qualified gait: an arcing candidate can increase this component. The heading-aware study uses a separate penalized selection objective, subtracting 0.05 per radian of final heading error and 1.0 times absolute lateral velocity, alongside the existing lateral-displacement and fall penalties. Long-trial straight-path qualification remains mandatory even when the penalized score improves.

### Completed directional refinement studies

`artifacts/cad_cartesian_straight` contains 108 seeded evaluations (random, hill climber and CEM; three seeds and 12 evaluations per method/seed), each 30 seconds with 3 seconds settling. Eight parameters varied: frequency, stroke, lift, duty factor, separate left/right stroke scales and contact-height offsets. Infeasible inverse-kinematics candidates are recorded with their reason and count against the evaluation budget. The original baseline and three highest penalized unique training candidates then received matched 30- and 60-second verification using the updated heading and actual joint-margin measurements. None passed every long-run gate. A CEM candidate reached 1.6903 cm/s complete-cycle body speed at 60 seconds, but yawed 58.7 degrees; another reached 0.2476 cm/s and yawed 32.4 degrees. Neither is recommended for forward-path control.

`artifacts/cad_cartesian_balance_refinement` preserves a further 16-case local grid around a positive hill-climber candidate, varying right contact height and right stroke scale. No case passed all gates. One reached approximately 1.31 cm/s with only −4.94 degrees final yaw but deviated by 32.6 degrees during the trial, showing why endpoint-only heading checks are insufficient. Final certification additionally requires at least 0.02 radian of actual clearance from every modeled joint limit throughout the measured motion; prescribed target clearance alone does not establish this.

The subsequently selected support-balanced Cartesian family was investigated separately by adjusting the fixed rear support pose. Its evidence is under `artifacts/cad_cartesian_refinement`; it must not be attributed to the preceding eight-parameter optimization study. All reported comparisons retain the same CAD-derived model, estimated masses, 6 V torque-speed envelope and 1 rad/s target rate cap.

### Fixed-finalist friction sensitivity

Finalist source: `artifacts/cad_cartesian_refinement/finalist.json` (left stroke scale 0.98; SHA-256 `b1feb44318760dbc05e555f096f0e2079928f23ffd46c779857fbe3c3771bd68`). The nine-case sweep holds this exact gait, CAD model, estimated mass, 6 V envelope, 1 rad/s rate cap and fixed rear support pose constant. Each case runs 30 seconds, excluding the first 5 seconds from speed measurement. Front/rear sliding friction coefficients are varied; torsional/rolling coefficients remain 0.005/0.0001. These are unmeasured sensitivity scenarios, not statistical confidence bounds.

| Front μ | Rear μ | Complete-cycle body speed (cm/s) | Final yaw (deg) | Maximum heading error (deg) | All direction/limit gates |
|---:|---:|---:|---:|---:|:---|
| 0.60 | 0.05 | 1.8975 | -2.23 | 3.96 | Pass |
| 0.60 | 0.10 | 0.8362 | -0.21 | 2.56 | Pass |
| 0.60 | 0.25 | 0.2570 | -1.07 | 1.98 | Pass |
| 0.80 | 0.05 | 2.3089 | -4.34 | 6.08 | Pass |
| 0.80 | 0.10 | 1.9598 | -5.41 | 6.99 | Pass |
| 0.80 | 0.25 | 0.3704 | -2.95 | 3.56 | Fail: lateral drift |
| 1.00 | 0.05 | 2.3473 | -4.54 | 6.30 | Pass |
| 1.00 | 0.10 | 2.1077 | -5.13 | 6.80 | Pass |
| 1.00 | 0.25 | 0.5699 | -0.96 | 2.20 | Pass |

All nine cases move forward and remain upright. Eight pass all heading, lateral and actual joint-clearance gates. The front-0.8/rear-0.25 case drifts −0.0211 m sideways, narrowly exceeding its 0.020 m bound, despite acceptable heading and joint margins. The measured speed range is 0.2570–2.3473 cm/s; this sensitivity means the nominal speed is not a floor-independent performance guarantee. The nominal front-0.8/rear-0.1 case achieves 1.9598 cm/s complete-cycle body speed in this 30-second test. The distinct 60-second finalist verification remains the source for the selected nominal headline speed; do not mix its measurement interval with this sweep.

Full evidence: `artifacts/cad_robustness_finalist_098/summary.json`, `friction_sensitivity.csv`, `friction_sensitivity.png`, and the nine per-case telemetry/plot folders. The earlier 0.96-scale sweep remains separately under `artifacts/cad_robustness_support_balanced_00`; it is not evidence for a different gait hash. No physical robot performance is claimed.

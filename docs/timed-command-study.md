# Separate 6 V timed-command gait study

The original controller, Pi runtime, gait library, model and earlier results remain intact. This study lives in `artifacts/cad_timed_reserve_v2` and uses `me193/sim/timed_runner.py`. The original held-endpoint runner is preserved for reproduction and testing.

## Corrected tracking reference

The robot sends a destination angle and a move duration, normally 20 ms. The [Hiwonder protocol, command 1 on page 4](https://engineering.purdue.edu/477grp4/Team/journal/img%20-%20Juho/week7/servo%20bus%20protocol.pdf) describes a uniform-speed move starting on receipt. Comparing the actual position during that move to its future endpoint adds intentional travel to the tracking-error measurement.

The separate runner interpolates an internal reference across the requested interval. It reports both error to that time-aligned reference and error to the destination. Requested velocity comes from the reference slope. The torque-capacity check continues to use the smaller estimated capacity at actual speed and requested speed; it is not calculated from the jump between sampled endpoints.

Two hypotheses are retained because the firmware's internal replanning and loaded control law are not documented:

- `previous_reference`: continue the internal reference from its previous value. This is the primary optimization hypothesis, not a measured firmware model.
- `measured_angle`: start each new reference at the actual joint position. With the retained pure PD controller, this repeatedly resets position error and can weaken gravity support. It is a sensitivity experiment, not proof that the physical servo behaves this way.

The nominal 2 ms solver applies the reference sampled at the end of each physics step and measures error at that same endpoint. A separate 1 ms model checks numerical sensitivity. The primary model does not include sequential serial arrival delays, 0.24 degree command quantization, electrical voltage sag, temperature or an identified integral/feed-forward controller.

## Fixed physical model and acceptance limits

The nominal model remains `me193-cad-mass-v5`, estimated total mass 2.534465424 kg, with passive bracket-limited foot pins and grippy pads on all four feet including edges. Geometry, inertias, contact settings, joint limits and PD gains (18 and 0.7) are unchanged.

At 6 V the retained estimated symmetric linear envelope uses 1.4709975 N m stall torque and 5.8177642 rad/s no-load speed. These endpoints and the straight-line interpolation are not a measured dynamometer curve or continuous-duty rating.

For all ten motors at every post-settling physics sample, raw unclipped model PD effort must remain at or below 80% of the estimated available torque. Every motor must have at most 3 degrees RMS and 6 degrees peak time-aligned error. Actual and requested speeds must remain below no-load speed; saturation fails qualification. These are explicit research screening limits, not manufacturer loaded-accuracy specifications.

Candidate gaits must also satisfy actual foot lift/unloading, no inversion/fall/nonfoot ground contact, joint margin, tilt, directional progress and drift checks. Optimizer proposals and rejected trials remain recorded. Final comparisons use 60-second trials with five seconds of settling. Startup is reported separately; steady-state qualification does not establish a safe physical startup or transition.

## Interpretation and reproducibility

Read `baselines/summary.json` for matched reference comparisons and `formal/*/manifest.json` for search bounds, seeds, budgets, source hashes and objective definitions. Formal proposals are distinct from baseline comparisons, broad screening, long holdouts and sensitivity checks. Learning-curve error bars show variation between optimization seeds, not hardware uncertainty. Any result is the best tested candidate within the recorded search, not a global optimum.

The earlier 0.89 cm/s result was conditional on the held-endpoint PD screening assumptions. It was not the robot's established maximum speed. The corrected experiment also remains conditional: raw PD effort depends on the assumed controller and is not an independent measurement of limb load. Loaded servo-angle/current measurements at 6 V are needed to identify the remaining controller uncertainty.

Final selections and slide assets are published only after replay, reserve/tracking review and sampled CAD clearance checks. No gait download automatically activates a robot. See [Steam Deck import](timed-gait-deck-import.md) for the separate experimental library.

## Completed reference comparison

Twenty-one matched 25-second trials compare seven fixed gait choices under three reference assumptions. The `reserve_forward` case is the earlier rejected speed08 probe; `reserve_forward_grid06` is the prior qualified 0.89 cm/s gait. These are baseline comparisons, not optimizer evaluations.

| Fixed gait | Reference | Speed | Peak capacity utilization | All gates pass |
|---|---|---:|---:|---|
| reserve_forward_grid06 | held_endpoint | 0.8981 cm/s | 0.7861 | True |
| reserve_forward_grid06 | previous_reference | 0.8986 cm/s | 0.7034 | True |
| legacy_forward | held_endpoint | 24.7951 cm/s | 8.0649 | False |
| legacy_forward | previous_reference | 24.9587 cm/s | 4.1298 | False |
| reserve_left | held_endpoint | 0.3573 degrees/s | 0.7730 | True |
| reserve_left | previous_reference | 0.3592 degrees/s | 0.7762 | True |
| reserve_right | held_endpoint | 0.2695 degrees/s | 0.7866 | True |
| reserve_right | previous_reference | 0.2717 degrees/s | 0.7861 | True |

All seven measured-angle/pure-PD reset comparisons fail one or more gates. In some cases requested speed reaches the estimated no-load limit, giving zero estimated available torque. The stored ratio then becomes extremely large because its denominator is floored numerically; this does not mean the physical motor produces trillions of N m. Comparison charts cap utilization bars at 10 and retain exact values in JSON.

## Selected full-minute nominal results

These are the selected completed long trials that pass both the nominal and 1 ms checks under the previous-reference hypothesis. The preferred right turn is a conservative fallback, not the fastest nominal-only candidate. Each uses 60 seconds with five seconds of settling; they are not a global optimum or a hardware measurement.

| Motion | Speed | Peak capacity utilization | Aligned RMS / peak error | Maximum tilt |
|---|---:|---:|---:|---:|
| forward | 0.013905 m/s = 1.3905 cm/s | 0.797122 | 2.049 / 4.280 degrees | 1.151 degrees |
| left | 0.684697 degrees/s | 0.798969 | 2.583 / 4.289 degrees | 1.128 degrees |
| right, formal fallback | 0.336718 degrees/s | 0.786184 | 2.258 / 4.091 degrees | 1.218 degrees |

The selected left/right maximum whole-body COM excursions are 0.93 cm and 6.91 cm respectively. The right fallback trades tighter pivoting for a passing reserve check at both numerical timesteps. Forward travel has 6.52 cm lateral displacement and 9.30 degrees final heading change; it is not a perfectly straight gait. All selected trials pass foot-lift, contact, inversion, joint-margin and tilt gates. Startup utilization is 0.710 forward, 0.936 left and 0.819 right; startup is excluded from steady-gait qualification and is not an approved hardware transition.

## Numerical sensitivity and right-turn tradeoff

All rows below are separate 60-second runs with five seconds settling. The 1 ms model changes only the numerical timestep and mesh path; geometry, mass, gains, motor envelope and exact candidate gait remain fixed. Turn rates are magnitudes in the requested direction. Forward drift means absolute lateral displacement; turning drift means maximum whole-body COM excursion from its post-settling start.

| Selected motion | Nominal speed | 1 ms speed | Nominal / 1 ms drift (cm) | Nominal / 1 ms peak utilization | Both pass |
|---|---:|---:|---:|---:|---|
| forward | 1.390542 cm/s | 1.378726 cm/s | 6.521 / 6.040 | 0.797122 / 0.786546 | Yes |
| left | 0.684697 degrees/s | 0.685932 degrees/s | 0.932 / 1.116 | 0.798969 / 0.799443 | Yes |
| right, formal fallback | 0.336718 degrees/s | 0.338000 degrees/s | 6.905 / 6.719 | 0.786184 / 0.785666 | Yes |

The left result remains very close to the 0.8 limit. Passing two timesteps is a numerical sensitivity result, not evidence of robustness to uncertain friction, voltage, controller behavior, payload, temperature, or manufacturing tolerances. Startup is excluded; for example the left 1 ms startup peak exceeds unity and must not be described as qualified.

Two tighter right-turn candidates remain clearly labeled alternatives rather than preferred paired-pass results:

| Right candidate | Nominal turn rate (degrees/s) | Nominal COM excursion (cm) | Nominal peak utilization | 1 ms peak utilization | 1 ms outcome |
|---|---:|---:|---:|---:|---|
| Frequency 0.950935 Hz | 0.350508 | 0.635 | 0.797632 | 0.801067 | Fails torque reserve |
| Frequency 0.9 Hz | 0.352571 | 2.154 | 0.795022 | 0.808364 | Fails torque reserve |
| Formal 0.701871 Hz fallback | 0.336718 | 6.905 | 0.786184 | 0.785666 | Passes all gates |

The 0.9 Hz candidate passed its 25-second 1 ms probe but failed the full minute; it was not promoted on the strength of that short result. Neither failed long result is rounded down or accepted by relaxing the 0.8 threshold. The selected fallback is slower and less tightly centered, but has more modeled reserve margin in both completed long trials.

Source paths beneath `artifacts/cad_timed_reserve_v2`: selected nominal trials are `holdouts/forward_frequency04_60s`, `holdouts/left_frequency07_60s`, and `holdouts/right_formal_best_60s`. Their sensitivity counterparts are `sensitivities/forward_timestep001_60s`, `sensitivities/left_timestep001_60s`, and `sensitivities/right_formal_best_timestep001_60s`. The rejected right sensitivities are preserved in `sensitivities/right_timestep001_60s` and `sensitivities/right_pair090_timestep001_60s`.

## Completed optimization accounting

The formal experiment contains **72 actual physics evaluations**: three motions, random search and hill climbing, two seeds per method, six evaluations per seed. The 12 common screening simulations and six IK-rejected screen proposals are separate. There are also 21 matched baseline simulations, two failed rescue trials of a larger-stride walking geometry, 24 scalar-frequency refinement trials, and two additional paired-frequency probes. That is **133 search/baseline physics calls**, excluding long validation, numerical sensitivity and video replays. The independent audit reproduces random proposals, hill-climber updates, generated trajectories, scores and source hashes.

The fastest short forward frequency trials 07 and 06 fail the full-minute reserve gate and remain preserved. The next candidate 04 passes. Left frequency candidate 06 also fails the long reserve check; candidate 07 passes. No motor limit or tracking threshold was relaxed to accept them.

For source reproduction, archived snapshots preserve the exact execution bytes. The original `quadruped.py` has a verified CRLF/LF-only difference between the Windows working file and Git normalization; both hashes are documented in the independent audit. Original production files were not rewritten merely to change line endings. Use a fresh output directory for a new run on another platform rather than overwriting the archived experiment.

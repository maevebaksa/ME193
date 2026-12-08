# Turning study with revised mass estimates

This study is research only. It uses `models/cad_mass_v5` and does not deploy new commands to the robot. Earlier turning results used different estimated masses and must not be treated as matched baselines.

The model has ten driven joints and four passive, CAD-limited foot hinges. The motor torque-speed envelope remains the nominal 6 V model. Commands update at 50 Hz, with a 5 rad/s target slew ceiling. Every trial starts with a one-time 3 mm minimum sole clearance, then settles for five seconds. No body-position controller or external propulsion force is applied.

## Search and qualification

`scripts/optimize_turning_v2.py` runs two independent seeds per turn direction. Each seed uses 32 cross-entropy evaluations followed by 16 hill-climbing evaluations. Thus each direction has 96 optimizer physics trials, excluding eight warm observations and rejected IK proposals. The full planned comparison contains 192 optimizer physics trials. CEM populations contain eight proposals; the best three members of the population plus incumbent pool determine the next mean and standard deviation. The hill climber adapts its proposal scale after accepted and rejected improvements.

`me193/sim/turning_v2.py` varies stride, frequency, stance, duty factor, inside counterstroke, front/rear stride ratios, relative phase, motor-driven weight transfer and fixed arm pose. Counterstroke changes the stance sweep direction without reversing the lift clock. Phase changes can represent different crawl orders, diagonal trot and intermediate patterns. All generated keyframes must satisfy the CAD profile's active-joint bounds with an additional commanded margin. IK rejection consumes a proposal but not a physics evaluation; both counts are retained.

The 20-second training trial has 15 seconds of measured motion. Qualification requires:

- No fall or inverted foot, no non-foot ground contact, and body tilt at most 10 degrees.
- Actual active-joint clearance of at least 0.03 rad.
- Actual measured foot lifting on every leg in at least 90% of complete cycles, with at least three complete cycles. Each lift requires every foot collision vertex at least 2 mm above the ground and less than 0.1 N contact force for at least 40 ms.
- Correct signed turning direction and maximum COM excursion at most 0.06 m.

Every qualifying trial outranks every nonqualifying trial. Among qualifying trials the objective is signed yaw rate minus a maximum-excursion-per-time penalty. Failed trials receive graded constraint penalties so the optimizer can improve feasibility; they can never be reported as qualified winners. The learning curve separately records the maximum qualified yaw rate, which may differ from the incumbent selected by the penalized objective.

Thirty- and sixty-second holdouts use a 0.15 m excursion ceiling and the same other gates. A useful right-turn improvement must also beat the matched prior right turn's yaw rate and maximum excursion. Dynamic support-hull margins are reported as diagnostics, not treated as proof of stability or required to remain positive throughout a trot.

## Provenance and reproducibility

Outputs are under `artifacts/cad_turn_v2/studies/left_strict` and `right_strict`. Each study archives exact driver, generator, physics runner, observer, clearance, kinematics, trajectory, validation, model and profile inputs. Each proposal records its seed, raw random draw, stage, iteration, parameters, measured metrics and acceptance score. Checkpoints retain RNG and optimizer state. Resume checks prevent mixing changed inputs.

The initial right study was stopped after eight warm observations and two CEM evaluations to add an explicit non-foot-ground-contact gate. Those ten exact-input observations were reclassified and imported into `right_strict`; they were not simulated twice. `warm_and_trial_reuse.json` records the source hashes. The original observations remain preserved under `studies/right`. Count unique measurements once when aggregating directories.

`scripts/plot_turning_v2.py` reads saved observations without modifying either study. Its two-seed uncertainty band is sample standard deviation, not a confidence interval. In-progress plots use only evaluation indices completed by both seeds for their aggregate band. Warm-start observations are excluded from the optimizer evaluation axis.

Final candidates still require independent long-run reproduction and sampled CAD interference checks. Simulation results do not identify real motor, contact or printed-part parameters; the accompanying assumption and stress studies are separate from nominal optimization.

### Reproduce the independent algorithm audit

From the repository root, with the project's simulation dependencies available, run:

```powershell
$env:PYTHONPATH='.sim-deps;.'
$env:OPENBLAS_NUM_THREADS='1'
python scripts/audit_turning_v2.py
```

This is read-only with respect to all study observations: it performs no physics jobs. It regenerates random proposals and gait trajectories, independently checks scores and constraints, reconstructs CEM/hill state, and writes `artifacts/cad_turn_v2/independent_optimizer_audit.json`. A complete audit requires exactly 192 unique optimizer calls. `--allow-incomplete` permits an explicitly partial audit while a study is running; it does not certify a final budget.

Frozen warm-start manifests contain absolute paths from the original Windows workspace. The auditor resolves their unique `artifacts/...` suffix under the current repository root and verifies the original file SHA-256. It rejects parent traversal and ambiguous/non-repository paths. Archived source keys accept either slash convention. A temporary-root test checks Windows-path relocation without moving the workspace or changing the frozen manifest.

For a new physics reproduction, choose a **fresh output directory** rather than replacing archived results, for example:

```powershell
python scripts/optimize_turning_v2.py --model-dir models/cad_mass_v5 --direction left --out artifacts/reproduction/left_new --seeds 19391 19392 --cem 32 --hill 16 --max-excursion .06
```

Repeat with `--direction right` and a separate fresh directory if required. This command launches expensive physics trials; it is distinct from the fast saved-data audit. Preserve dependency versions and archived source/model hashes when comparing reproduction results.

## Completed optimizer and long-run findings

Both directions completed their declared budgets: 192 optimizer physics evaluations, 16 warm observations and 33 rejected IK proposals (12 left, 21 right). The two seeds in each direction each completed 32 CEM and 16 hill-climbing evaluations. Additional holdouts and assumption scenarios are validation costs, not optimizer evaluations.

The 20-second objective alone was insufficient for selecting the least-drifting left turn. Its fastest short-trial candidate had only 2.58 cm maximum excursion during training but reached 13.25 cm over 60 seconds. It remained upright and lifted its feet, yet failed the desired improvement over the prior left turn's 6.73 cm excursion. A different, slightly slower optimizer proposal achieved both improvements. No additional optimization was required; the lower-excursion candidates came from the same completed study.

These are matched 60-second observations on the same V5 model, control timing and motor assumptions:

| Direction and candidate | Signed yaw rate (degrees/s) | Maximum COM excursion (cm) |
|---|---:|---:|
| Prior left baseline | 1.6417 | 6.7253 |
| Left proposal 0023, low drift | 1.9728 | 3.9837 |
| Left proposal 0032, slightly faster | 1.9883 | 5.3024 |
| Prior tight right baseline | 1.7521 | 11.3023 |
| Right CEM compact fallback | 2.6240 | 6.5248 |
| Right proposal 0040, balanced | 2.8470 | 8.0182 |
| Right proposal 0036, faster | 2.9816 | 10.5340 |
| Right short-score winner | 3.0549 | 12.6515 |

All rows above passed the nominal fall, foot orientation, actual lifting, joint-margin, body-tilt and non-foot-contact checks. The last right candidate fails the stricter aim of less excursion than the prior baseline despite passing the generic 15 cm holdout ceiling. `studies/holdout_comparison.json` provides exact source paths and values, and separate robustness summaries retain all failures.

The balanced right proposal 0040 passed all 24 declared model, push and servo-response scenarios. Left proposal 0023 passed 18/24: reduced friction, explicit torsional/rolling contact and increased pin damping exposed four actual-lift failures; stiff contact at the smaller timestep and halved servo gains exposed excessive excursion. Left proposal 0032 passed 21/24, repairing those friction/contact/pin-damping lift failures. Its remaining failures were excessive excursion in both stiff-contact cases and insufficient actual lifting with halved servo gains. Neither left gait should be described as robust across all tested assumptions.

Proposal 0032's four push directions were applied at 18.142 seconds, the lowest recorded COM support margin before 29.5 seconds with at least half the robot's weight carried by ground contact. All four passed. Other candidate suites used 12-second pushes, so those push tests are not identical phase-matched comparisons. The support-margin criterion is a quasi-static diagnostic and does not prove a dynamic tipping limit.

The fixed candidate records `right_strict/selected_balanced.json`, `left_strict/selected_low_drift.json` and `left_strict/selected_contact_alternative.json` retain exact commands, 30/60-second metrics, scenario sources and failed gates. No additional optimizer was run after the declared 192 evaluations. Scenario pass counts describe these specific engineering tests, not probabilities of success on hardware.

The final main choices are **right proposal 0040** (2.8470 degrees/s, 8.0182 cm maximum excursion over 60 seconds; 24/24 scenarios) and **left proposal 0032** (1.9883 degrees/s, 5.3024 cm; 21/24 scenarios). The left choice favors broader tested contact behavior over proposal 0023's smaller nominal excursion. Proposal 0023 remains the lower-drift alternative, with its six sensitivity failures disclosed. Compared with their matched prior commands, the main choices improve nominal turning speed and reduce maximum excursion; the left choice still has the three specific limitations above.

Matched old-left counterchecks show that its stiff-contact cases passed at about 0.85 degrees/s and 3.4–4.8 cm excursion, whereas the new left command exceeds the 15 cm excursion limit in both. This is a real tested regression under those assumptions, not merely an untested hardware caveat. Both old and new left commands fail the actual-lift criterion with halved servo gains. The lower-drift proposal 0023 also regresses relative to the old command under explicit torsional contact and increased pin damping; proposal 0032 passes those cases. Baseline sensitivity records are retained under `baseline_robustness/left_stiffness_cases`, `left_pd_case` and `left_contact_cases`.

Combined evidence preserves the earlier folder labels: `final_robustness/left_alternative` contains the now-selected proposal 0032, while `final_robustness/left` contains proposal 0023. Candidate identity and source hashes, rather than folder naming alone, determine which commands were tested.

# Four-leg gait study

`me193.sim.quadruped.make_quadruped_gait(profile, ...)` generates portable periodic IK trajectories for all eight leg motors while holding the two arm motors fixed. Crawl uses FL, RR, FR, RL recovery ordering and duty factor at least 0.75. Trot pairs FL/RR and FR/RL. Per-side stroke and height, rear stroke/lift, front/rear centers, frequency and duty factor are configurable. Every frame must remain inside assumed active-joint limits with a commanded margin; unreachable IK is rejected rather than clipped.

The current study uses `models/cad_passive`, with the user's confirmed four freely pinned feet. The controlled Cartesian endpoint is the pin center, not the passive sole or centroid. Planned recovery is not evidence of actual loss of ground contact. The previous rigid-foot study directory is historical and its performance claims are superseded.

Run headlessly:

```powershell
$env:PYTHONPATH=(Join-Path (Get-Location) '.sim-deps')
python scripts/run_quadruped_study.py --model-dir models/cad_passive --out artifacts/cad_quadruped_reproduction --no-video
```

Initial screens compare crawl and trot with all feet at sliding friction0.8, and front0.8/rear0.1. Coefficients are exploratory, not measured. The user confirmed pad coverage includes contact edges. All trials preserve the CAD masses, ten6V actuator torque-speed envelopes and1rad/s target slew. No passive foot actuator, spring or invented stop is introduced.

The selected baseline family/contact receives equal random, hill-climber and cross-entropy search budgets: three seeds, eight evaluations each,18seconds with3seconds settling. Learning curves report maximum upright phase-aligned base speed versus evaluation with across-seed spread. Candidate ranking penalizes yaw, lateral motion, falls and insufficient actual joint margin. Equal search budgets do not imply global optimality.

Final qualification requires positive whole-body COM and cycle-aligned base speed at30and60seconds, no fall, endpoint yaw within15degrees, maximum heading deviation within20degrees, lateral displacement at most max(2cm,20%of forward displacement), and actual active-joint margin at least0.02rad throughout settling and motion. All8leg motor targets must cycle and arm targets remain fixed. Candidate commands alone cannot establish physical joint-stop clearance; actual simulated margins are recorded separately.

The final verified result is 2.5101 cm/s whole-body COM speed over54.998 seconds after settling (1.38049m forward); phase-aligned base speed is2.5211cm/s. Endpoint yaw8.355 degrees, maximum13.216 degrees, lateral0.19217m and actual active-joint margin0.06805rad pass the stated gates. Independent replay found zero active joint-stop constraint steps and zero actuator torque on all four passive feet.

This fast crawl assumes grippy material on ALL four feet (friction0.8). Applying the exact gait with rear friction0.1 produced a159.26degree turn over60seconds, so it is NOT a forward recommendation for slippery rear pads. Coefficients remain unmeasured.

The movie, frame sequence, learning curves and full report are in `artifacts/cad_quadruped_passive`. Equal-budget searches total72evaluations; a separate24evaluation local refinement produced the winner. This is the fastest verified candidate among those tested, not a global optimum. Existing front-only releases are not silently reused with this different model.

The study manifest records the generator hash at evaluation time. An exact archived copy is `artifacts/cad_quadruped_passive/generator_at_study.py`; its outdated centroid wording was subsequently corrected in the maintained generator docstring without changing numeric behavior. Reproduction uses a fresh output directory so source-version mismatches cannot silently reuse cached trials.

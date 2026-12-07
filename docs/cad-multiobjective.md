> **Superseded rigid-foot study.** These results use the earlier fixed-foot model and do not predict the physical robot with freely pinned feet. Use [the corrected model](passive-feet-model.md), [Milestone 9](../Milestone%209/START_HERE.md), and [Milestone 10](../Milestone%2010/START_HERE.md) for current assignment evidence. Old data is retained only for reproducibility; do not present its speeds as corrected-model results.

# CAD multiobjective comparison

Two actual MuJoCo hill-climbing runs used the same seed 4, twelve evaluations, parameter bounds, initial posture, rear-sliding contact assumptions and 5-second training horizon. Front legs paddle; rear and arm commands remain fixed. Hill-climber trajectories can diverge after an objective changes an accepted candidate. This is a small single-seed experiment, not evidence of statistical superiority.

The score is `forward_speed_m_s - energy_weight × abs_mechanical_work_J / measured_interval_s - impact_weight × peak_ground_contact_force_N - fall_penalty - lateral_penalty`. The speed-only condition sets both new weights to 0; the weighted condition uses 0.001 and 0.00001. Both retain the same fall and lateral-drift penalties. The weights define an engineering tradeoff, not a physical unit conversion. Mechanical work is not electrical battery consumption; peak contact force is not an integrated impact impulse.

| Search objective | Verify speed(cm/s) | Absolute work(J) | Mean absolute mechanical power(W) | Peak ground force(N) | Fell |
|---|---:|---:|---:|---:|---|
| speed_only | 0.4070 | 6.970 | 0.774 | 31.693 | False |
| energy_impact | 0.4070 | 6.970 | 0.774 | 31.693 | False |

Both objectives selected the same gait in this small experiment; the added weights produced no measured energy or impact improvement.

Verification trials last 10 seconds including 1 second settling, and are separate from winner selection. Positive/negative forward displacement and failed motion are retained exactly as measured. A lower weighted score penalty does not guarantee that each separate metric improves on longer verification.

Frozen posture source: `artifacts\cad_runs_sliding\optimization\hillclimb_0.json best.gait`. The complete copied gait and model hash are in `artifacts/cad_multiobjective/manifest.json`. Front friction 0.8 and rear friction 0.25 are exploratory assumptions, not measurements. The profile supplies the real CAD geometry and approximate mass properties; the runner applies the configured 6V servo envelope.

These runs use flat terrain. Separate obstacle scenarios elsewhere in the project place a block at x=0.5m; merely enabling that environment does not establish that the robot reached or crossed the obstacle. No obstacle-traversal claim is made here.

Reproduce from the repository root: `python scripts/run_cad_multiobjective.py`. Per-evaluation histories, each selected gait, 10-second telemetry and plots, and the comparison figure are under `artifacts/cad_multiobjective/`.

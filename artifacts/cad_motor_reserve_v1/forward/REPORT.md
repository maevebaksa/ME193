# Forward optimization with modeled motor reserve

## Current evidence

The fastest short-trial candidate from the completed speed-only refinement is `artifacts/cad_motor_reserve_v1/forward/speed_local_v1/proposal_08.json`: **0.743031 cm/s**, peak utilization **0.786319**. Long-run results are listed separately below; short-trial qualification never overrides a failed holdout.

The earlier formal winner, `formal_v2/hillclimb_19502/proposal_0009.json`, passed the automatic 30-second check and an independently run 60-second check. The 60-second result was reused with exact gait equality and source hashes in `formal_v2/verification/best_60s.json`, rather than simulated twice. Its verified speed is approximately 0.521052 cm/s; startup demand is reported separately from the post-settle qualification window.

## Search accounting

- Initial protocol: 23 completed random/hill calls, stopped at a flat feasibility score. `formal_v1/STOPPED_PROTOCOL_REVISION.json` preserves counts and the interruption record.
- Revised formal comparison: **64 physics calls**, two methods × two independent seeds × 16 evaluations. It found 3 short-trial qualifying observations. IK rejections: 5; these are not physics trials.
- The revised common warm pool reused 42 existing observations without repeating their physics. Continuous clearance and unloading penalties improved ranking of infeasible candidates; the motor/tracking/lift gates were not weakened. Revision2 explicitly includes a 10-degree body-tilt gate.
- An aborted initial revision2 seed attempt is preserved under `formal_v2/aborted_seed_reuse`. Its three completed exploratory records are outside the fresh-seed formal comparison; two repeated earlier random commands. Do not count them as additional independent formal observations.
- Separate speed-only local method: **10 trials**, frequency/stroke coordinates only, seeded by the qualifying formal winner. No error bars or independent-seed claim applies to this local method.
- Static holds, unloading diagnostics, parent-coordinated probes and holdout verifications are separate from both optimizer budgets.

## Hard requirements and interpretation

All ten actuators are checked at every post-settle physics step. Raw PD effort must remain at most 0.8 of the smaller estimated available torque at achieved speed and mean slew-limited target speed. Per-joint tracking RMS must be at most3 degrees and peak at most6 degrees. Speed/enforced-saturation checks also apply. Actual lifting, no fall/inversion/non-foot ground contact, joint margin, forward direction and heading/lateral bounds remain required.

This is model-based reserve, not measured load factor of safety or a continuous servo/thermal rating. No voltage, torque limit, controller gains, CAD joint ranges or robot mass were strengthened to obtain the result. The source model remains `me193-cad-mass-v5` at the 6 V reference assumptions.

Use `formal_v2/learning_curves.png` for the two-seed random/hill comparison and `speed_local_v1/local_search.png` for the separate local method. Their iteration axes must not be combined. Exact failures and source snapshots remain beside each study.

## Independent long-run checks

| Holdout | COM cm/s | Peak utilization | Nominal qualification |
|---|---:|---:|---|
| forward_0009_60s | 0.521052 | 0.694839 | PASS |
| forward_speed08_60s | 0.714477 | 0.807678 | FAIL — not recommended |

Short-trial qualification does not override a failed long holdout. The 0.743 cm/s local candidate failed its 60-second reserve check (peak≈0.80768), so it is not a verified improvement.

## Separate coupled speed grid

12 new physics calls, 12 declared proposals; exact matches can reuse prior observations. Its fastest short-trial candidate is `artifacts/cad_motor_reserve_v1/forward/speed_grid_v2/proposal_06.json` at 0.898566 cm/s with peak utilization 0.786134. Only a passing long holdout can promote it. See `speed_grid_v2/coupled_grid.png`; these trials are not included in the two-seed formal curves.

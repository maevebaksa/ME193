# Optimized turning research

These are baked **forward-sampled research trajectories**, not deployable left/right controller commands. The current sampler would transform a turn again if commanded left/right. No hardware qualification or controller publication is claimed.

Budget:96 optimizer physics evaluations (12 random +12 adaptive hill-climb ×2 seeds ×2 directions), plus4 initial baseline evaluations. Invalid IK proposals are separately logged and excluded from the physics budget. Long replay, video and friction sensitivity are separate validation costs.

Objective = requested-sign unwrapped yaw rate in degrees/s −10×net centroid translation rate in m/s. Left is positive yaw; right is negative. This weighted score is not pure yaw rate. Invalid scores at or below−1001 are rejection sentinels, not measured performance. Learning curves plot the score and yaw of its selected incumbent separately. Error bars are population standard deviation across only two seeds, not confidence intervals. A yaw point missing in either seed is omitted from the mean/error bar rather than treating failure as zero.

| Direction / trial | Selected | Yaw deg/s (requested sign) | Composite score | Tilt deg | Margin rad | All feet lift | Net drift m/s | Path length m | Maximum excursion m | Valid |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---|
| left baseline / 60s | False | 0.45888 | 0.26006 | 9.068 | 0.13929 | True | 0.01988 | 4.7668 | 1.0935 | True |
| left seed 19381 / 60s | False | 1.15019 | 1.08155 | 4.086 | 0.16136 | True | 0.00686 | 3.4179 | 0.3779 | True |
| left seed 19382 / 60s | True | 1.53667 | 1.52510 | 4.860 | 0.07569 | True | 0.00116 | 5.0965 | 0.0638 | True |
| right baseline / 60s | False | 0.35435 | 0.14203 | 6.960 | 0.13931 | True | 0.02123 | 4.8610 | 1.1677 | True |
| right seed 19381 / 60s | True | 1.63911 | 1.53144 | 5.390 | 0.12087 | True | 0.01077 | 4.5396 | 0.5958 | True |
| right seed 19382 / 60s | False | 1.54601 | 1.51110 | 4.184 | 0.11456 | True | 0.00349 | 5.7770 | 0.2174 | True |

## Speed versus excursion tradeoff

Left score-selected seed19382: 1.5367deg/s requested-direction yaw, 0.0638m maximum centroid excursion.
Alternative seed19381: 1.1502deg/s, 0.3779m excursion; long-trial valid=True. Its excursion is not smaller than the selected candidate.
Right score-selected seed19381: 1.6391deg/s requested-direction yaw, 0.5958m maximum centroid excursion.
Alternative seed19382: 1.5460deg/s, 0.2174m excursion; long-trial valid=True. This alternative wanders less but was not selected by the declared weighted score.

Choose based on measured motion and task needs; the declared score is not a minimum-excursion objective. Both seed candidates remain available as research evidence.

[Relative centroid paths](turn_paths.png) show baseline and both60-second candidates after settling, with equal x/y scale within each panel. Circle marks the start and X the end; yaw labels use the requested direction sign.

[Alternative tighter right-turn movie](../validation/right/alternative_seed19382_video_30s/gait.mp4) shows seed 19382, not the score-selected turn. Its 30-second unwrapped yaw is -38.223 degrees and all-foot lift=True. This alternative has numeric simulation evidence only; the selected candidate’s exact-CAD audit does not cover it.

Reproducibility: [independent optimizer audit](../independent_optimizer_audit.json). Long-run procedure: [validation script](../../../scripts/validate_turning.py). Archived per-study optimizer and physics sources accompany the manifests.

Qualification requires correct signed yaw>3degrees, no fall/inverted feet, actual active-joint margin≥0.02rad, body tilt≤15degrees and all-foot lift over at least three complete cycles. Foot lift uses the audited physics-step collision-mesh clearance/unloading tracker; commanded pin lift is not proof.

The50Hz centroid path includes gait oscillation. Path length per yaw radian is not a fitted turn radius. Net displacement can hide loops; neither the objective nor these measurements guarantee turning in place. Open-loop cycles do not mean calibrated degrees.

All trials use the v4 CAD-constrained model, nominal6V motor envelope,5rad/s target slew,3mm initial sole clearance and5s settling. Nominal foot friction is assumed0.8. Separate0.64/0.96 friction trials retain their own pass/fail outcomes; do not substitute a sensitivity result for nominal performance.

Exact-CAD audit files were supplied and copied under cad_audits; read their scope, sampled phases and completion fields. Their presence alone does not establish a continuous swept-volume or hardware proof.

The two-seed random-then-hill sequence is one sequential search design; it is not an independent random-versus-hill benchmark. Forward-gait optimization budgets and results remain separate.

## Fixed-gait friction sensitivity

| Direction | Sliding friction | Requested yaw deg/s | Tilt deg | Valid | Failed gates |
|---|---:|---:|---:|---|---|
| left | 0.64 | 1.53922 | 4.723 | True | None |
| left | 0.96 | 1.52301 | 4.921 | True | None |
| right | 0.64 | 1.60422 | 5.064 | True | None |
| right | 0.96 | 1.50474 | 5.561 | True | None |

## Separate 50 Hz controller-rate replay

Same selected commands evaluated with the archived50Hz held-command runner. These60-second checks are not optimizer evaluations or controller deployment. Read timing manifests for exact source and derived-runner hashes.

| Direction | Requested yaw deg/s | Tilt deg | Net drift m/s | Maximum excursion m | Valid | Failed gates |
|---|---:|---:|---:|---:|---|---|
| left | 1.50484 | 4.869 | 0.00135 | 0.0742 | True | None |
| right | 1.56917 | 5.224 | 0.01072 | 0.5922 | True | None |

# Matched latest-qualified forward baseline

These three25-second trials (5 seconds settling) replay the exact gait from `artifacts/cad_motor_reserve_v1/holdouts/forward_grid06_60s/gait.json` with held endpoints and both isolated timed-command hypotheses. They use the same nominal v5 model,6 V curve, gains and50 Hz commands.

The earlier18-case comparison in the adjacent `baselines` directory retains a case named `reserve_forward`. That case is the earlier `forward_speed08` probe, which failed its separate held60-second torque-reserve gate. It is not the latest qualified forward benchmark. Its records remain unchanged and must be labeled as a previously rejected probe when plotted alongside this corrected benchmark.

`summary.json` uses the same row schema as the original baseline comparison. Values are actual fixed-command comparisons, not optimization evaluations. Both timed modes are unmeasured internal-reference hypotheses; neither is identified LX16A firmware behavior.

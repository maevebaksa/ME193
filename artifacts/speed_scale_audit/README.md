# Rear-left swing and playback speed audit

The user's report identifies rear-left lift, not front-left lift. The earlier front-support-margin observation is therefore insufficient to explain the observed behavior. Static planned rear-left support margins are positive in all three examined gaits: sole / conservative pin-triangle margin is 53.1 / 28.4 mm for manual-baseline, 41.1 / 15.2 mm for recovered-crawl, and 38.0 / 12.0 mm for the supported candidate. These calculations assume flat stance soles, estimated CAD masses, and nominal joint tracking.

`per_leg_static_support.json` contains the per-leg results. No left/right servo trim was applied or recommended.

## Matched speed comparison

The archived `gait.json` is the packaged supported crawl. Both tests use two complete cycles after 3 s settling, original CAD hinge stops, 0.0005 s physics steps, full-pad friction 1.8, the same estimated 6 V motor envelope, and the same initial gait pose. Only the playback speed scale changes. The existing physics runner is instrumented in memory to save signed body roll; its source is not edited.

| Metric | Scale 0.25 | Scale 1.0 |
|---|---:|---:|
| Forward speed (cm/s) | 0.4065 | 0.3968 |
| Body tilt peak (degrees) | 4.21 | 6.46 |
| Tracking error peak (degrees) | 3.82 | 11.18 |
| Unclipped torque demand / available torque peak | 0.814 | 2.915 |
| Loaded-foot tilt peak (degrees; load above 0.1 N) | 9.14 | 63.07 |
| Rear-left swing minimum signed roll (degrees) | −2.57 | −4.77 |
| Rear-left toe-edge contact total (s) | 0 | 0.80 |
| Falls | none | none |
| Stop overtravel (degrees) | 0 | 0 |

Negative body roll means the robot's left side (+Y) moves downward. Translation of the center of mass in Y is a separate measurement and must not be described as body lean. At scale 0.25 the nominal model does lean left mildly while RL lifts, but does not reproduce a collapse: all other three feet retain contact during the RL swing. At scale 1.0 the left roll becomes larger; RL later reaches 58.15° tilt under at least 1 N of load, with toe-edge contact episodes. RR reaches 63.07°. Tracking and torque gates fail, despite positive planned support margins.

Increasing playback fourfold provides no net speed gain in this test and makes passive-foot behavior substantially worse. This is evidence against globally removing the 25% scale for this candidate, not proof that 25% solves the real robot. Actual selected gait/scale, contact geometry, servo tracking, real load distribution, floor friction and calibration remain necessary to connect this model result to the observed robot. Startup from the standing pose and robustness were not tested.

Full metrics, signed roll traces, and foot contact traces are in `scale025/` and `scale100/`. `comparison.json` collects both results. Reproduce with `scripts/run_speed_scale_audit.py`; it never sends hardware commands.

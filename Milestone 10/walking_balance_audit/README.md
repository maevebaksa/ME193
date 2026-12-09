# Walking balance audit

The deployed manual baseline and recovered crawl have symmetric left/right foot paths (half-cycle offset); no constant left servo-height error was found. The estimated CAD-mass center of mass lies about 4.4 mm left and 38–42 mm forward of the base origin. Front-leg swing has less support margin than rear-leg swing, especially while the front-left leg is lifted.

Static audit uses all CAD foot mesh vertices within 2 mm of each level sole bottom to construct the projected support polygon. It assumes the three planned stance feet remain flat and contacting. It is NOT a measured contact polygon. Minimum sole margins: manual baseline −2.38 mm, recovered −6.17 mm, new candidate +5.63 mm. The new candidate still has a negative conservative foot-pin triangle margin (−20.23 mm), so it depends on finite sole contact.

A seeded differential-evolution search adjusted only common robot-forward foot translation, with no left/right trim: −2.301 mm bias plus 35.966 mm smooth front-swing modulation. Original sources are unchanged. See optimization.json for every valid evaluation and candidate.json for the full result. Search was bounded to 8 generations / 12 candidates; this is not a proof of global optimum.

## Matched dynamic comparison

Both gaits used original CAD hinge stops, full pad friction 1.8, 25% playback, the same estimated 6 V motor model, 30 s total / 3 s settling, and 0.0005 s physics steps (2.18 measured cycles).

| Metric | Recovered baseline | Supported candidate |
|---|---:|---:|
| Speed (cm/s) | 0.3933 | 0.5332 |
| Body tilt peak (degrees) | 7.090 | 4.205 |
| Loaded-foot tilt peak (degrees) | 21.999 | 9.139 |
| Lateral drift magnitude (mm) | 3.559 | 6.148 |
| Tracking peak (degrees) | 4.032 | 3.819 |
| Torque utilization peak | 0.827 | 0.813 |
| Falls | none | none |
| Stop overtravel (degrees) | 0 | 0 |

The candidate improves nominal tilt and speed but worsens lateral drift. It cannot be called a proven fix for the real left lean. Packaging marks it TEST and hardware_validated=false. Simulation starts at the gait's phase-zero pose, not the real Stand-to-walk transition. Pad/bracket latching, thermal behavior, measured servo response, uncertain masses, and robustness are not validated. Do not replace older gaits based on these trials.

Fine-step metrics and full telemetry are in recovered_baseline_fine/ and supported_candidate_fine/. The unsuffixed trial folders retain the earlier matched 0.001 s exploratory comparison. comparison.json contains machine-readable results. scripts/package_supported_crawl.py packages the candidate only after the fine-step gates pass; it never sends commands or installs a gait.

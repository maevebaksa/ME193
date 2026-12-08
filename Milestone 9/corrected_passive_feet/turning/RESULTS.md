# Left/right turning results

Twelve fixed-command research trials; 20 s each, with 5 s settling excluded. These are not optimized or hardware-qualified turns. The model, grippy pads and nominal 6 V motor assumptions are unchanged.

| Case | Yaw (deg) | Rate (deg/s) | Max body tilt (deg) | Fell | Minimum joint margin (rad) | All feet lift | Numeric stability gates |
|---|---:|---:|---:|---|---:|---|---|
| crawl_runtime_pivot_left | 16.872 | 1.125 | 13.082 | False | 0.10412 | False | True |
| crawl_runtime_pivot_right | -15.534 | -1.036 | 10.197 | False | 0.12232 | True | True |
| crawl_short_inner_stride_left | 6.580 | 0.439 | 9.055 | False | 0.13929 | True | True |
| crawl_short_inner_stride_right | -5.263 | -0.351 | 6.904 | False | 0.13931 | True | True |
| straight_trot_runtime_pivot_left | -1.913 | -0.128 | 104.794 | True | -0.03395 | False | False |
| straight_trot_runtime_pivot_right | -84.210 | -5.615 | 94.313 | True | -0.03444 | False | False |
| straight_trot_short_inner_stride_left | 32.358 | 2.158 | 14.671 | False | -0.03549 | False | False |
| straight_trot_short_inner_stride_right | -33.610 | -2.241 | 15.874 | False | -0.03791 | False | False |
| fast_trot_runtime_pivot_left | -7.105 | -0.474 | 127.188 | True | -0.03550 | False | False |
| fast_trot_runtime_pivot_right | 11.968 | 0.798 | 16.176 | False | -0.05382 | False | False |
| fast_trot_short_inner_stride_left | 27.252 | 1.817 | 18.474 | False | -0.03561 | False | False |
| fast_trot_short_inner_stride_right | -34.711 | -2.314 | 16.628 | False | -0.03479 | False | False |

The slow crawl is the only tested family that passes the numeric stability gates in both requested directions. Its half-length inside-stride arcs also retain all-foot lift, but turn slowly: about +0.439 and -0.351 degrees/s. The original crawl pivot-left trial stays upright but fails the every-foot-lift criterion.

Both fast trot variants fail the stability gates with the current pivot command and with the tested half-length inside-stride arcs. Some cases fall or even rotate in the wrong direction. Forward performance must not be used to certify turning. Published fast-gait metadata now disables turning; the runtime rejects manual and scripted turn requests, and the native Drive page shows the restriction. It holds servo targets rather than disabling torque on a rejected manual turn.

Next useful development is a dedicated slower turning gait, optimized for signed yaw rate while requiring measured stability, joint clearance and controlled translation. Left and right must be qualified independently. The simple forward-turning radius approximation is not appropriate for the failed cases. No turn-angle calibration or physical performance is claimed.

The earlier-gait wind/damage experiments and forward optimizer budgets remain separate. Raw gait, metrics and telemetry for every trial are in the case folders. Literature and applicability limits are in docs/turning-research.md.

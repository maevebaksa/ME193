# Left-turn motor-reserve study

Research simulation only. The frozen nominal v5 model uses the estimated 6 V motor curve. Post-settle demand reserve is not a measured servo load factor, current limit, or thermal rating.

Three seed screens preceded 12 local optimizer physics calls: CEM, hill climbing and random search, four calls each, one common seed and warm observation. This small local comparison has no across-seed error bars. Warm reuse and long holdouts are excluded from its optimizer budget.

All optimizer trials last 25 seconds, including 5 seconds settling. The objective rewards signed yaw rate and penalizes COM excursion; the selected candidate need not have the single largest raw yaw rate.

| Method | Proposal | Valid short trial | Yaw (deg/s) | Max COM excursion (m) | Peak utilization |
|---|---:|---|---:|---:|---:|
| cem | 0 | True | 0.304954 | 0.041126 | 0.737334 |
| cem | 1 | True | 0.270774 | 0.029699 | 0.742488 |
| cem | 2 | True | 0.258178 | 0.031606 | 0.751029 |
| cem | 3 | True | 0.266932 | 0.040084 | 0.777897 |
| hill | 0 | True | 0.300357 | 0.038282 | 0.733354 |
| hill | 1 | True | 0.290229 | 0.035526 | 0.736176 |
| hill | 2 | True | 0.287486 | 0.036382 | 0.739321 |
| hill | 3 | True | 0.291747 | 0.039838 | 0.742373 |
| random | 0 | True | 0.269964 | 0.024621 | 0.744976 |
| random | 1 | True | 0.357279 | 0.025444 | 0.772995 |
| random | 2 | True | 0.358179 | 0.036196 | 0.747904 |
| random | 3 | True | 0.356259 | 0.043025 | 0.750741 |

## Separate 60-second holdouts

| Candidate | All gates pass | Signed yaw (deg/s) | Excursion (m) | Peak utilization | RMS / peak tracking (deg) |
|---|---|---:|---:|---:|---:|
| left_seed00_60s | True | 0.279981 | 0.085649 | 0.734842 | 1.9049 / 3.7949 |
| left_local_best_60s | True | 0.355839 | 0.054161 | 0.772995 | 1.9822 / 3.6487 |

Required post-settle limits: utilization ≤0.8, joint RMS tracking ≤3°, peak tracking ≤6°, plus all foot-lift, direction, contact, joint-margin and orientation gates. Startup is reported separately and is not qualified. Short trials allow at most 0.06 m excursion; the frozen 60-second validator allows 0.15 m. No hardware transfer or exact CAD motion audit is claimed here.

The manifest and sources directory preserve the exact model, generator, observer, bounds, and method inputs. No physics or model limits were changed during this search.

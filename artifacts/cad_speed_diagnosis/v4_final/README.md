# Corrected-model speed diagnosis

Both 60-second replays preserve the exact original commands, model and motor physics. Their recorded metrics must reproduce before this report is generated. These are diagnostic evaluations, separate from optimizer learning curves.

| Gait | Stroke (mm) | Frequency (Hz) | Duty | Stance reference (cm/s) | Measured COM (cm/s) |
|---|---:|---:|---:|---:|---:|
| Hand-coded baseline | 60.00 | 0.4000 | 0.8000 | 3.0000 | 2.7382 |
| Extended-arm trot | 143.13 | 1.1241 | 0.6129 | 26.2520 | 22.4893 |

Larger steps, faster cycling and support coordination explain the higher requested travel rate. This comparison changes several gait parameters together, so it does not isolate one cause. The motor envelope and 6 V supply assumption are unchanged.

The stroke × frequency / duty value is a reference, not a strict robot speed ceiling: leg scaling, body shifts, tracking and contact motion all matter. Contact slip is calculated at contact points, rather than treating ankle-pin movement as slip. Lifting the feet during swing does not imply zero slip during stance.

Per-case diagnosis.json and CSV files retain RMS joint tracking errors, torque-demand clipping, rate-limit activity, FK pin tracking and contact slip. Their notes about the earlier short large-step trial refer to the shared diagnostic implementation; both trials in this report are the explicitly identified v4 60-second trials. This remains simulation evidence, not measured hardware speed.

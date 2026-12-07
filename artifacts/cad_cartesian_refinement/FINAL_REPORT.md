# Final constrained Cartesian candidate

The selected candidate achieved **1.951 cm/s whole-robot centroid speed** over 54.998 measured seconds in the CAD-derived MuJoCo model. Phase-aligned base speed was 1.964 cm/s. It remained upright and passed the specified heading, lateral-drift and actual joint-limit-margin checks at both 30 and 60 seconds. This is the **fastest tested qualifying neighbor**, not a proven global optimum or a hardware measurement.

| Trial duration | Measured interval | Centroid cm/s | Phase-aligned base cm/s | Final yaw | Maximum heading error | Lateral shift | Actual joint margin | Pass |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| 30 s | 24.998 s | 1.9181 | 1.9598 | -5.41° | 6.99° | -1.67 cm | 0.02578 rad | True |
| 60 s | 54.998 s | 1.9510 | 1.9636 | -14.73° | 14.73° | -7.12 cm | 0.02578 rad | True |

Selection required positive centroid and phase-aligned base speed; no fall; absolute endpoint heading ≤15°; maximum heading deviation ≤20° throughout the measured interval; lateral displacement ≤max(2 cm, 20% of forward displacement); and at least 0.02 rad actual margin from every assumed joint stop throughout the whole trial, including settling. Faster curved paths and candidates supported by artificial joint-stop constraints were rejected.

## Exact parameters

- Frequency 0.374 Hz; stroke 54.1 mm; lift 24.8 mm; stance duty 0.578.
- Alternating front legs; left stroke multiplier 0.98, right 1.0. Front target-height offsets are both 0.
- Front neutral hip +0.03 rad and knee +0.735 rad relative to the imported CAD pose.
- Fixed rear foot target x=−0.031m, z=−0.15m, solved by the actual CAD IK. Rear joint commands are listed in the finalist metadata and remain constant for the entire gait. Both arm commands remain constant.
- Target slew limit 1 rad/s; conservative 6 V actuator torque-speed envelope.
- Front friction 0.8; rear friction 0.1; torsional 0.005 and rolling 0.0001. These coefficients are **unmeasured assumptions**. The user confirmed pad coverage includes the contact edges.

## Neighbor comparison and interpretation

With every other parameter held fixed, left multiplier 0.96 passed at 1.9275 cm/s base speed and -12.90° final yaw. Multiplier 0.98 passed at 1.9636 cm/s and -14.73°. Multiplier 1.02 reached 2.0008 cm/s but failed the endpoint-yaw limit (-19.39°). The selected 0.98 candidate is close to the endpoint threshold; see the separately run friction sensitivity study rather than treating nominal qualification as physical robustness.

The search changed course when longer evaluations exposed curved motion and loaded recovery strokes. It combined seeded random trials with bounded, geometry-informed posture and balance sweeps. Initial short-duration speed alone was not used to declare the final gait straight. Detailed trial records preserve unsuccessful candidates rather than fabricating a monotonic physical improvement. The original provisional model speeds are not comparable to this final CAD/mass/contact model.

## Evidence and reproduction

- Portable trajectory: `artifacts/cad_cartesian_refinement/finalist.json` (root integration assigns the stable release ID).
- 30-second annotated video, frames, telemetry and plots: `artifacts/cad_cartesian_refinement/finalist_30s/`.
- 60-second telemetry and metrics: `artifacts/cad_cartesian_refinement/support_balanced/trial_01/`.
- Machine-readable report: `final_report.json`; neighboring-candidate chart: `final_neighbor_comparison.png`.

```sh
python -m me193.sim run --gait artifacts/cad_cartesian_refinement/finalist.json --model models/cad/robot.xml --duration 60 --settle 5 --slew 1 --friction-scenario rear_low_drag --out artifacts/cad_cartesian_refinement/reproduction --video
```

The robot uses estimated CAD masses, homogeneous printed-material inertia and simplified collision proxies. Hardware remains unvalidated: actual servo calibration, foot clearance, friction and actuator behavior are not established by these deterministic runs.

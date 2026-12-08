# Final v4 forward-gait validation

Model: `me193-cad-clearance-v4`. Four feet remain passive, with CAD-derived bracket stops; all eight leg motors participate. Motor capability remains the nominal 6 V estimate, with a 5 rad/s command slew ceiling. All speeds below are simulated.

| Choice | 30 s trial COM speed | 60 s trial COM speed | Maximum body heading excursion in 60 s |
|---|---:|---:|---:|
| Straighter extended-arm default | 22.5511 cm/s | 22.4893 cm/s | 2.1301 degrees |
| Fastest refined tucked-arm option | 24.5896 cm/s | 24.4508 cm/s | 10.0882 degrees |

Five seconds of settling are excluded from each trial's speed measurement. The final refined run covers 13.4474 m forward during its measured interval. Its maximum body tilt is 3.1633 degrees, and its minimum active-joint margin is 0.098585 rad. Each foot clears and unloads in all 60 complete gait cycles. The foot-sole tilt can reach 34.7809 degrees without inversion; this is distinct from body tilt.

The dedicated checker independently replayed both variants and verified no falls, no inverted feet, zero active/passive joint-stop constraint steps and zero actuator torque on passive foot pins. Exact gait hashes and replay measurements are in `artifacts/cad_validation/final_dynamics_summary.json`.

The straighter variant's exact-solid CAD scan contains neutral/entry checks and 16 commanded plus 16 actual cycle poses. The refined variant contains 46 poses: CAD neutral, 13 arm-entry samples, 16 commanded cycle samples and 16 actual cycle samples. Both completed with zero unintended intersections above 0.01 mm³. Adjacent upper/lower knees are covered by the separate exact-solid angular bound scan and all-time simulated joint-margin checks. Evidence is in `v4_trot_final_clearance` and `v4_extras_final_clearance` under `artifacts/cad_validation`. This is discrete pose sampling, not continuous swept-volume or manufactured-tolerance certification.

The final movie contains 900 decoded frames at 30 fps and 960×640 resolution. Its gait and physics metrics exactly match the recorded 30-second trial; `refined_fast_video/video_validation.json` retains the movie hash and checks. A separate 50 Hz target-timing replay reaches 24.3309 cm/s with the same foot-lift and joint-margin qualifications.

The software suite passed 242 headless tests before final data replacement. Four publication tests passed again after replacement, covering source-command identity, model/limit/rate compatibility, Home/phase reset, model-specific download and actual localhost UDP transfer. After turning research identified failures, 37 targeted checks passed, including ten new turn-policy tests, native-controller tests and publication checks. Fast-gait manual/script turns are rejected; forward trajectories are unchanged. No real serial bus, GPIO, gamepad, BLE radio or robot was actuated.

The optimization record distinguishes 216 formal evaluations across three methods and three seeds, a separate 12-evaluation trot CEM refinement, and two eight-evaluation supplementary hill climbs. The matched arm comparison is separate. Earlier environment/damage experiments use the preceding 22.892 cm/s gait and are labeled accordingly. Forward qualification does not establish stable turning, disturbance recovery or hardware performance.

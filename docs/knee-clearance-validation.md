# Independent knee-clearance audit

Exact STEP solid checks exposed adjacent upper/lower leg interference that the nominal v3 MuJoCo collision proxies do not represent. Consequently, the published v3 4.68 cm/s crawl and the 7.1 cm/s large-step lifting seed are **not certified collision-free trajectories**. Their numerical replay results remain reproducible for the incomplete model. Corrected constraints and new qualification are required before physical-transfer claims.

## Ownership and transform checks

The RR upper `legdualservo` part052 is a bridge between horn/back-coupler interfaces; lower `legsingleservo` part060 surrounds servo body part057. The knee horn058/back-coupler056 belong to the upper bridge, while057 and060 form the moving lower assembly. Isolated source-mesh views in `artifacts/cad_validation/rr_knee_ownership.png` support this partition; assigning057 to the upper link would detach it from its lower housing. The RR knee axis is CAD +Z (robot +Y), through robot coordinates (−0.2260791074, −0.0905350847, 0.0129736605) m.

All original component solids were read from the STEP assembly with their occurrence transforms. Each upper/lower pair is checked except same-rigid-body pairs and the ten documented servo shaft/horn mating groups. Neutral poses have no positive-volume interference above 0.01 mm³. A direct RR pair check at hip zero and at a nonzero common hip rotation gives the same overlap, confirming that adjacent knee clearance depends on relative knee angle.

An initially reported conflicting phase angle came from reading the live scan's newest pose after it had advanced; the saved pose records were correct. The large-step seed's conflicting phase0.125 has RR knee **−0.64411155 rad**, not −0.44875 rad. Independent isolated checks find no overlap at −0.44875 rad, consistent with the bounds below.

## Connected clear intervals about CAD neutral

The scanner tests both directions in 0.05 rad increments within the original ±1 rad knee range, then bisects the first collision bracket twelve times. Collision means any checked pair has intersection volume above **0.01 mm³**. These are ideal-geometry clear-side bounds with no guard band added.

| Knee | Clear minimum (rad) | Clear maximum (rad) |
|---|---:|---:|
| FL | −1.000000000 | 0.720861816 |
| FR | −1.000000000 | 0.693969727 |
| RL | −0.457958984 | 1.000000000 |
| RR | −0.505578613 | 1.000000000 |

An endpoint of ±1 means no collision was found before the original nominal boundary; it does not establish clearance beyond it. First-collision brackets are about 0.000012207 rad wide. The practical search should retain a separately declared planning and actual-motion margin, such as 0.02 rad, inside these bounds. That margin is a modeling buffer, not a measured manufacturing tolerance. Discrete coarse angular scans and the small positive-volume threshold are not a general proof against every arbitrarily narrow interference interval.

A second check uses copied BRep geometry through `BRepBuilderAPI_Transform` rather than the scanner's placed-shape transformation. For every knee, a point 0.02 rad inside the measured bound has zero overlap and a point 0.02 rad outside has about 5.25 mm³ overlap. The saved results are `knee_clearance/independent_transform_check.json`.

## Confirmed affected poses

- Published `bracket-four-leg-fast`, phase0, RR knee−0.660625884 rad: upper052 overlaps lower servo057 by **224.028 mm³** and lower bracket060 by **51.473 mm³**.
- Large-step seed, commanded phase0.125, RR knee−0.644111553 rad: corresponding overlaps are **183.050 mm³** and **42.807 mm³**.
- Large-step seed, sampled actual late-cycle phase0: RL upper042 overlaps lower servo047 by **47.159 mm³** and lower bracket050 by **11.790 mm³**. Thus the concern is not limited to desired targets that the motor never reaches.

The initial full-body scan also found front-knee overlaps at commanded recovery poses. It was stopped after eight commanded poses and one actual-cycle pose to prioritize all four knee bounds. In checked poses, recorded overlaps were adjacent upper/lower pairs; incomplete sampling does not certify all chassis, inter-leg or transition clearance.

Reproducible tools and evidence are under `artifacts/cad_validation`: `check_full_clearance.py`, `large_seed_clearance/entry_clearance.json`, `check_knee_clearance.py`, `knee_clearance/knee_clearance.json`, exported original component BReps, and `knee_clearance/published_crawl_phase0.json`. The final knee JSON records the source STEP hash, pair identities, every sampled angle and volume, clear/blocked brackets and exclusions. No nominal model, motor capability, calibration or published gait was altered by this audit.

## Corrected v4 model regression

`tests/test_cad_knee_limits.py` passes **four focused tests**. The corrected `me193-cad-clearance-v4` model's compiled joint ranges, actuator control ranges, profile and URDF all match these independent clear-side records. All 85 mesh files, component ownership, link mass/inertia and actuator gains/torque settings are unchanged from v3. Exactly ten actuators and four unactuated passive foot pins remain; passive limits, damping and lack of spring/holding torque are preserved. Archived source hashes, model-output hashes and the original STEP hash match. These checks establish the model correction, not the performance of any replacement gait.

The v4 120 mm / 0.8 Hz candidate subsequently passes a bounded non-knee exact-solid scan: CAD neutral, initial stance, eight commanded cycle poses and eight measured late-cycle poses have zero intersections above 0.01 mm³. The scan includes hip/chassis, other-leg, arm and foot/other-link pairs; only same-body, documented servo mating and separately constrained adjacent-knee pairs are excluded. Actual passive-foot angles come from its 60-second telemetry. Evidence: `artifacts/cad_validation/v4_screen_clearance/entry_clearance.json`. Its source geometry remains the unchanged original STEP; the report identifies both v4 gait identity and v3 geometry-profile provenance. This is a sampled clearance result for that specific candidate, not continuous-path certification or automatic clearance of later optimized gaits.

The subsequent CEM seed 1 fallback (`verification/cem1_early_60s`) passes a denser **16 commanded plus 16 actual-cycle pose** scan, again with no unintended non-knee overlap. Its exact gait SHA256 is `65f02db985aad2a80abe6795a4b27600fc23f6842f02850768d5754311b70f02`. Independent 30/60-second dynamics replays give 13.263738/13.239642 cm/s and actual lifting in 25/25 and 55/55 complete cycles per foot. Minimum active margin is 0.150645 rad; there are no active/passive stop constraint steps, inverted-foot steps, falls or passive-foot actuator torque. Maximum all-time sole tilt is 17.904 degrees. Evidence: `v4_cem_final_clearance/entry_clearance.json` and `lift_cem1_early_30s_certification.json` / `lift_cem1_early_60s_certification.json` under `artifacts/cad_validation`. This is a fully checked fallback while the extended search finishes, not a declaration that it is the final fastest candidate.

The formal hillclimb seed2 high candidate also completed all16 commanded and16 actual-cycle exact-solid samples without overlap (`v4_hill2_high_clearance/entry_clearance.json`). Independent matched30/60 replay measured15.091234/15.084823cm/s, with29/29 and64/64 full cycles lifted on every foot and minimum active margin0.084387rad. It remains a checked historical fallback.

## Published default trot qualification

The extended-arm default completes neutral/entry plus16 commanded and16 measured late-cycle exact-solid samples without unintended intersections above0.01mm³. Evidence: `artifacts/cad_validation/v4_trot_final_clearance/entry_clearance.json` (`scan_complete: true`). Its unchanged source gait SHA256 is `0504bd3929ca7a7329b8a9a9f95f790bb9cca064cd6bdfb1a46a0725d1723be4`. Independent30/60-second replay yields22.551085/22.489265cm/s, actual lifting in28/28 and61/61 complete cycles on every foot, minimum active margin0.119839rad and maximum heading error2.130143degrees over60seconds. No active/passive stop constraint, passive motor torque, foot inversion or fall occurs. Sole tilt reaches33.846degrees during motion; feet are not rigidly held level. The CAD result remains discrete pose sampling, not continuous startup-path or manufactured-tolerance proof.

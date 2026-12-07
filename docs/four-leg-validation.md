# Independent four-leg gait validation

**Current result: corrected v3 bracket model independently certified; 155 tests pass.** The final gait achieves 4.678833 cm/s centroid speed over the 60-second verification, with all soles within 2.911° of downward and no inversion. See the final section for publication, rate and movie checks. The earlier v2 free-hinge finalist below ran with inverted rear feet; those speed claims remain withdrawn. Historical sections document how the issue was found and corrected.

This follow-up checks four-leg propulsion separately from the previously certified front-only paddle. Testing remains headless; no desktop window or focus is manipulated. Physical gait certification is pending selection and long-run evidence.

**Model correction in progress:** the user confirmed that all four foot bottoms rotate freely on pins. The earlier rigid-foot physics results, including front-only speed certification, do not represent this mechanism and are superseded. Previous generator tests establish the old software contract only; corrected-model validation must include four passive hinges and exactly ten actuators. The preservation baseline below identifies the superseded rigid-foot model, rather than preventing the required correction.

## Preservation baseline

The following SHA-256 hashes were captured before four-leg implementation. They identify files that must remain unchanged during this extension; model mesh integrity is also covered by the existing CAD manifest and tests.

| File | SHA-256 |
|---|---|
| `models/cad/manifest.json` | `794c8a3981088b4fab88a7f506562aa2e337f9cda7f6f6e26a0086550139e25c` |
| `models/cad/profile.json` | `330d69474165a494c1da7ba7bc156485259815605ffa2e5cb2e935cbc02d60a5` |
| `models/cad/robot.urdf` | `04e4a5e8a451456e7e2dd42146362c0e9c7192a31c3ea599bdcff61cc8ce5a8e` |
| `models/cad/robot.xml` | `ccd8ecaa6be1ffb63d4bdeff7f08df1dab84de6ff6e10f22deadf0796ca5fdf4` |
| `gaits/cad/forward.json` | `ea727382418f0f75eeaa895079706eee4d63148775ec120cb38acb2ac69b2d3c` |
| `gaits/cad/forward-balanced.json` | `a9e6b3a19ca6e7ddb8e7e29d286f6aae412002628af354137c7257632c6f0ab5` |

## Certification requirements

- All eight leg joints must vary over the cycle; arm targets remain fixed.
- Actual CAD FK must reproduce generated Cartesian foot paths within the assumed joint limits.
- The portable trajectory must use `front_only: false`, retain all ten joint mappings, fit the UDP command limit, and pass release/download/runtime control without treating moving rear legs as fixed support.
- Final recorded behavior must match the distributed gait. Long trials must report signed centroid/base speed, heading excursions, lateral drift and actual joint-limit margins. Active joint-stop support is not accepted as a substitute for verified hardware stops.
- Existing front-only publication files and the CAD model must remain unchanged.

## Generator and interoperability results

The initial independent `tests/test_quadruped.py` suite passed **14 tests in 1.33 seconds**. Both crawl and trot cycle all eight leg joints while keeping both arm targets fixed. Every generated keyframe is checked against actual MuJoCo toe-site forward kinematics for all four legs. Crawl schedules at most one planned recovery at a time; this does not guarantee physical foot unloading.

Tests also cover configured command margins, invalid/unreachable paths, periodicity and direction commands. A dry-run runtime moves all eight leg joints with bounded 1 rad/s slew and preserves a manually positioned arm. The generated gait passes a model-specific release/download roundtrip alongside the existing front-only primary and then a real localhost UDP upload, selection, arm, manual and disarm sequence. Its command fits the 60,000-byte transport cap. This establishes software compatibility, not physical gait performance.

Reproduce headlessly with the local environment:

```powershell
$env:PYTHONPATH='.sim-deps'
$env:PYTEST_DISABLE_PLUGIN_AUTOLOAD='1'
$env:QT_QPA_PLATFORM='offscreen'
.venv/Scripts/python.exe -m pytest tests/test_quadruped.py -q
```

The local UDP test requires an environment that permits loopback sockets. Final 30/60-second performance certification remains pending a selected gait.

## Corrected passive-foot model audit

The corrected model lives separately in `models/cad_passive/`, with model ID `me193-cad-passive-v2`; the old rigid-foot model remains available as historical evidence. After migrating the four-leg tests to this corrected model, **20 targeted tests passed in 3.84 seconds**: 14 quadruped checks and six additional passive-mechanism checks.

- The compiled model has fourteen hinge joints plus the floating base, and exactly ten servo actuators. The four foot-pin hinges have no actuator, spring, friction lock or armature. Their modeled damping is 0.001 N·m·s/rad and their rotation is unlimited.
- Each hinge axis is coaxial with the actual CAD foot's 4 mm-radius cylindrical bore. Its axis is robot +Y. Foot component mass and inertia move into separate pad bodies exactly once; total robot mass remains unchanged.
- All 85 visual meshes retain their original world placement at zero joint angles, checked against the earlier CAD assembly model.
- With gravity disabled, an applied torque rotates each passive joint without actuator torque or spring restoring force. Ground-contact trials likewise produce passive foot rotation with zero actuator torque.
- The controlled kinematic endpoint is now the **pin center**, fixed to the lower leg. Rotating the passive foot moves its centroid but does not move this pin. Four-leg Cartesian path tests now verify pin trajectories, not a commanded sole angle or exact sole clearance.
- The runner still addresses ten active joints by name despite added passive degrees of freedom. Its active-joint limit metrics contain only those ten servos. Old-model gaits are rejected by the corrected model ID; model-specific download excludes old rigid-foot gaits, and the corrected four-leg gait passes real localhost UDP transport.

Unknown physical properties remain: actual pin friction/damping, mechanical rotation stops and their compliance, bearing clearance, foot/pad mass details, and measured contact coefficients. Unlimited passive rotation and small damping are explicit simulation assumptions, not measurements. The user confirmed that pads cover contact edges, but this does not establish their friction coefficients. Long-run gait performance, passive-foot orientation and contact behavior must be evaluated anew; earlier rigid-foot speed/straightness certifications are superseded.

## Corrected final candidate: independent 60-second reproduction

The selected `artifacts/cad_quadruped_passive/finalist.json` matches the behavior saved in `fast09_60s/gait.json`. An independent 30,000-step reproduction in `artifacts/cad_validation/certify_passive.py` verified model/profile hashes, all 85 mesh hashes, actual actuator/passive movement and the recorded metrics:

- Centroid speed **2.510075 cm/s**, from 1.380491 m over 54.998 measured seconds.
- Phase-aligned base speed **2.521116 cm/s**.
- Final heading change **8.355 degrees**; maximum heading excursion **13.216 degrees**; lateral displacement **0.192167 m**, within the specified 20%-of-forward gate.
- No fall; no active joint-limit constraints in any step. Minimum active-joint limit margin **0.068051 rad**.
- All eight actual leg joints move, with ranges **0.1615–0.5121 rad**. The four passive foot hinges move **0.4930–1.1772 rad** and receive **exactly zero actuator torque** throughout the measured interval.
- Arm command targets remain fixed. Small actual arm deflections under gravity/contact loads are not commanded arm motion.

The detailed result is `artifacts/cad_validation/passive_fast09_60s_certification.json`. This candidate assumes **all four pads have sliding friction 0.8**, including the rear pads. It does not inherit the earlier slippery-rear contact scenario. Hardware performance remains unvalidated and depends on actual rear-pad material and unmeasured pin/contact properties. This is a bounded-search simulation result, not a global optimum.

The full headless regression suite after the passive-model correction passed **122 tests in 19.60 seconds**. Final publication/default configuration and video checks must additionally use the corrected v2 model ID.

The separate independent **30-second** reproduction also matches its saved record: centroid **2.463270 cm/s**, phase-aligned base **2.502462 cm/s**, maximum heading **9.171 degrees**, final heading **9.060 degrees**, lateral displacement **0.045315 m**, minimum joint margin **0.068834 rad**. All eight leg joints move, all four feet rotate passively, and no passive actuator torque or active joint-stop constraint occurs. See `passive_fast09_30s_certification.json`.

## Publication, UI and movie verification

**Final full regression: 125 tests passed in 64.13 seconds.** Qt and SDL remained offscreen/dummy throughout; the user's desktop was not controlled. This supersedes earlier test-count milestones.

The published `gaits/cad-passive/four-leg-fast.json`, ID `passive-four-leg-fast`, matches the certified trajectory and joint definitions. `configs/robot-cad-passive.json` uses model `me193-cad-passive-v2`, that default gait, and its exact phase-zero pose for home/startup with a three-second transition. Tests check actual dry-run completion of startup and model-specific release/download followed by real localhost UDP upload, selection, arm, manual and disarm using the published file.

An offscreen native-controller check verifies the Drive status displays the all-four-grippy-pad requirement and warns against slippery rear pads. The motor assignment selector contains exactly ten motor joints and no passive pin joints.

The corrected final movie decodes as **900 frames, 30 fps, 960×640, 30 seconds**. Its saved gait matches the published file, and its displacement/elapsed-time calculation reproduces **2.463270 cm/s**. The last decoded frame was visually inspected: robot and passive pads are visible, with readable world-distance ruler and time/displacement overlay. The last-frame displacement is slightly earlier than the final metrics endpoint because frames are recorded at 30 Hz. Evidence is saved as `passive_movie_certification.json` and `passive_movie_last_frame.png` under `artifacts/cad_validation/`.

## Rear-foot inversion diagnosis

Independent replay of the v2 30-second finalist confirms that the CAD meshes are correctly oriented at the CAD zero pose: all four sole outward normals point downward. The freely rotating model then flips RR at **0.130 s** and RL at **0.466 s**, during initial settling. RR is inverted for 14,936 of 15,000 physics steps, and RL for 14,768; both spend most of those steps in ground contact. Neither front foot inverts. Results are in `artifacts/cad_validation/orientation_fast09_30s.json`.

The foot COM is approximately 10.547 mm below its pin at the CAD zero pose, which provides gravitational restoring torque. This alone does not prevent the simulated initial contact flip. The real bracket/leg interference must be represented from CAD, and orientation must be checked throughout startup and locomotion. Arbitrary foot position servos or invented angular stops would not be a valid correction.

## CAD bracket correction: independent pre-search audit

`models/cad_bracket/` uses model ID `me193-cad-bracket-v3`. Its passive angular bounds come from exact STEP foot-versus-adjacent-leg solid intersections, rather than guessed rotation limits. The scan defines first interference at 0.01 mm³ overlap and uses the last clear angle; no extra guard band is claimed.

| Passive pin | Lower clear angle | Upper clear angle |
|---|---:|---:|
| FL | −116.1844° | +63.8156° |
| FR | −114.5337° | +65.4663° |
| RL | −79.0396° | +100.9604° |
| RR | −75.3329° | +104.6671° |

The independent audit reloads exported BRep solids, checks their volumes against the original CAD manifest, applies a separate transform implementation, and recomputes intersections 0.1° inside and outside every boundary. All eight boundaries give the expected clear/interfering result. Evidence: `artifacts/cad_validation/cad_interference_verification.json` and `verify_cad_interference.py`.

**Thirteen targeted tests passed in 7.63 seconds.** The three new bracket tests verify exact compiled limits, ten actuators, no spring/servo holding inside the allowed foot interval, and correctly directed passive constraint force only beyond the CAD limits. Sole-down initialization places all four soles flat at t=0; it sets only the starting free coordinates and applies no subsequent orientation control. Robot mass is unchanged. Additional tests independently verify gravity's restoring torque from the actual foot COM lever arm.

Runner orientation checks now include initial orientation, every physics step including settling, separate post-settling statistics, and 50 Hz passive-angle/world-normal/actuator-torque telemetry. A regression test detects the old v2 rear-foot inversion. A synthetic narrow-range test confirms that invalid sole-down startup is rejected; that synthetic test is explicitly not evidence for the actual CAD bounds.

The v3 model represents geometric interference with compliant numerical joint limits. It does not identify the real bracket's material compliance, backlash, print tolerances or friction. Fresh v3 long-run certification must require no sole inversion throughout startup and locomotion and no active-servo stop exploitation. Previous v1/v2 speeds remain historical and withdrawn.

## Per-foot contact accounting audit

Two additional tests wrap the actual MuJoCo contact-force callback and independently reconstruct forces over every physics step. Both a ground-plane trial and a raised world-body platform trial pass: no contact force is counted twice, platform contacts are included, each CSV row matches the independent per-foot sum, peak values agree, and loaded/unloaded counts partition all measured steps at the 0.1 N threshold. Summed foot force does not exceed the total world-contact normal force. The bracket test module now passes **five tests** (4.90 seconds for this run).

These metrics sum contact-normal magnitudes; they are not a world-vertical force component when touching an obstacle's side. The 50 Hz CSV can miss peaks between samples, so reported peaks and loaded-step counts correctly use every physics step. No force or state is modified by the accounting instrumentation.

## Portable target-slew validation

`tests/test_target_slew.py` passed **17 tests in 0.68 seconds**. Invalid declared rates (including NaN, infinity, booleans, strings and out-of-range values) are rejected. A gait exceeding the local robot ceiling is rejected during service construction and upload, with no gait file written.

A subsequent regression also rejects declaring target slew on the unslewed pure-sinusoid representation, preventing silently ignored rate metadata. The slew module now passes **18 tests**.

Actual runtime increments are checked at declared 0.5, 1, 1.5 and 2 rad/s. A 0.7 rad/s gait produces exactly identical 100-step command traces under local ceilings of 0.7, 2 and 5 rad/s. Thus raising the ceiling does not silently increase a lower-rate gait's verified target slew. Legacy trajectories without the new field retain their local configured rate. Final publication must additionally match `metadata.target_slew_rad_s`, the local ceiling and the simulation's recorded rate.

## Final v3 certification and publication

The final frozen gait is `gaits/cad-bracket/four-leg-fast.json`, ID `bracket-four-leg-fast`, model `me193-cad-bracket-v3`. Its declared target slew is **3 rad/s**, matching both recorded trials and the local ceiling in `configs/robot-cad-bracket.json`. The modeled 6 V servo torque-speed envelope is unchanged. Startup and home match the exact phase-zero sample over three seconds; a robot profile capped at 2 rad/s rejects this gait at service startup and upload.

Independent per-step reproductions of the exact selected 30/60-second trials produce:

| Measurement | 30 s trial | 60 s trial |
|---|---:|---:|
| Centroid speed | 4.689485 cm/s | 4.678833 cm/s |
| Phase-aligned base speed | 4.747345 cm/s | 4.700182 cm/s |
| Forward displacement after settling | 1.172277 m | 2.573265 m |
| Lateral displacement | −0.131091 m | −0.307802 m |
| Maximum heading excursion | 5.870° | 5.944° |
| Final heading change | −5.340° | −0.775° |
| Maximum sole tilt, all feet/all steps | 2.911° | 2.911° |
| Minimum active-joint limit margin | 0.066088 rad | 0.066082 rad |

Both trials have zero inverted-foot steps, no falls, **zero active or passive joint-stop constraint steps**, and **zero passive-foot actuator torque**. All eight leg joints move. All four feet rotate freely while their soles remain nearly level; the final motion does not rely on bracket-stop support or hidden foot orientation control. Per-foot loaded/unloaded counts reproduce the source records exactly. The feet remain loaded for most of the cycle, so this is four-leg propulsion with substantial sliding contact, not a claim that each planned recovery completely lifts off.

Evidence is in `artifacts/cad_validation/bracket_cap_3.0_30s_certification.json`, `bracket_cap_3.0_60s_certification.json` and matching `_feet.csv` files. All 85 model asset hashes and the model/profile hashes were checked against the recorded trials. Published behavioral fields match both source trials exactly.

**Final regression: 155 tests passed in 27.59 seconds**, entirely headless/offscreen. This includes the actual published-gait release/download/UDP roundtrip, startup/home, lower-ceiling rejection, Drive grippy-pad requirement, and exactly ten servo assignments with no passive pins offered as motors.

The final 3 rad/s movie decodes as **900 frames, 30 fps, 960×640, 30 seconds**; its saved gait and metrics match the published behavior. The decoded final frame and both rear/side detail images were visually inspected: the flat soles face downward, the passive pin/bracket arrangement is visible, and rear feet are not inverted. `bracket_movie_certification.json` records the movie check. All four pads use friction 0.8 as a simulation assumption; hardware speed, pin friction and material compliance remain unmeasured.

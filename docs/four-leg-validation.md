# Independent four-leg gait validation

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

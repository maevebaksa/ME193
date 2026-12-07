# Independent CAD and compatibility validation

**Superseded physics model:** after these checks, the user clarified that the four feet rotate freely on pins. The results below document the earlier rigid-foot model and must not be presented as performance certification for the corrected robot. Software transport tests remain useful, but gait speeds, support/contact analyses and dynamic qualification require rerunning with passive foot hinges. See `four-leg-validation.md` for the correction audit.

Validated on 7 December 2026 with MuJoCo and the supplied STEP-derived model. The independent testing agent owns `tests/test_cad_model.py`; production model and control changes are reviewed separately.

## Geometry, mass and kinematics

- All 85 included robot component meshes appear once in URDF and MuJoCo. The external golf ball is excluded. Every final link-local mesh reconstructs the original extracted assembly tessellation after the documented proper rotation, within 0.00000008 m numerical tolerance. This checks conversion fidelity, not STEP tessellation accuracy or physical manufacturing tolerance.
- All 11 link transforms match an independently evaluated URDF joint chain against MuJoCo at three nonidentical joint poses. All ten revolute joints participate. Toe positions use actual CAD offsets, not provisional segment lengths.
- All four legs pass numerical IK reachable-target roundtrips; out-of-plane targets and invalid initial joint positions are rejected. The separate analytical CAD FK/IK implementation also matches MuJoCo toe sites at all three poses.
- Link inertia tensors are positive definite and satisfy principal-inertia triangle inequalities. URDF masses/inertias match the manifest and compiled MuJoCo model, and independent component-level parallel-axis summation reproduces every link tensor.
- Total estimated mass is 2.718931 kg: the battery contributes the user-specified 0.362873896 kg once, Raspberry Pi assembly 0.046 kg once, and ten servo assemblies 0.054 kg each, distributed over their imported component pieces. These are bookkeeping checks; printed-part densities, shell estimates and manufacturer estimates remain uncertain.
- The neutral spawned model has no active penetrating contacts. Tests deliberately lower each actual foot mesh onto the ground and verify contact friction is the assigned pad coefficient, including rear 0.1 despite a grippier floor. MuJoCo mesh collision uses convex collision geometry; this is not an exhaustive self-collision clearance certification throughout every possible joint pose.

## Control and update interoperability

- Both paddle modes and all four direction commands hold the four rear targets and two arm targets exactly constant over multiple cycles; front targets vary within their configured envelopes.
- Cycle boundaries are continuous and finite-difference velocities respect the analytical target-speed bounds.
- Runtime support-pose entry respects the configured 1 rad/s slew and then holds rear targets fixed. Manual arm positions remain independent of locomotion. A physically simulated joint may deflect from its target under load; constant target does not mean a welded joint.
- Simulator trials use the paddle sampler and 1 rad/s target slew, record asset hashes, calculate signed centroid speed in m/s and cm/s, and reject a mismatched model ID. Initial simulation joint placement is an initialized pose rather than a replay of robot startup.
- Release roundtrip tests provide distinct provisional and CAD-model bundles. Each client receives only its own model's gait; an unknown model is rejected.

## Reproduce

PowerShell, using the local dependency installation:

```powershell
$env:PYTHONPATH='.sim-deps'
$env:PYTEST_DISABLE_PLUGIN_AUTOLOAD='1'
$env:QT_QPA_PLATFORM='offscreen'
.venv/Scripts/python.exe -m pytest tests/test_cad_model.py tests/test_paddle.py tests/test_sim.py -q
```

The targeted suite passed all 25 tests. The complete suite passed **81 tests in 17.92 seconds**, including the native controller, actual isolated demo launcher, HTTP/UDP control, watchdog, motor setup, safety and release handling. Local loopback network tests must run where local sockets are permitted.

No test establishes hardware calibration, measured friction, verified servo thermal capability, physical gait speed, or completed discussion-board/portfolio posting. Signed backward speed is not forward-locomotion success. Assignment evidence should distinguish these assumptions and unsuccessful trials explicitly.

## Portable Cartesian trajectory follow-up

`tests/test_trajectory.py` adds 16 checks: periodic interpolation and reverse/turn sampling; fixed rear/arm targets; envelope, phase, missing-joint, malformed descriptor and mixed-format rejection; runtime slew; and actual canonical motor ID mapping.

The generated 80-frame Cartesian gait passes a complete model-specific release/download/controller-to-robot UDP roundtrip, including upload and selection. Every generated stance keyframe has constant actual MuJoCo toe height; recovery reaches the requested approximately 20 mm lift. Linear interpolation between joint-space keyframes and runtime slew can deviate from the ideal Cartesian curve, so this does not claim exact constant toe height between keyframes or under physical load.

Phase-aligned speed is reported only after a complete cycle. Tests verify cycle counts, recorded period/end time and timestep tolerance, and check that legacy IK uses its actual 1 Hz sampler rather than the gait descriptor frequency. CAD direct IK uses its own 0.5 Hz period. Whole-interval signed centroid speed remains separately reported. Long-run verification is essential: short trials can misidentify transient displacement as sustained forward travel. Failed or backward trials must remain labeled accordingly.

## Independent contact audit: why some Cartesian trials move backward

`artifacts/cad_validation/diagnose.py` reproduces 30-second physics trials with 3 seconds of settling, the same estimated servo torque-speed envelope and 1 rad/s command slew. CSV files contain actual foot collision-mesh minimum heights, normal loads, phase labels and joint tracking/saturation diagnostics at 50 Hz. `provenance.json` identifies the exact model, profile and input records.

| Trial | Base displacement over 27 s | Front recovery contact | Front hip saturation |
|---|---:|---:|---:|
| Tucked 1, synchronized | +1.277 mm | 100% both feet | FL 0%, FR 8.9% |
| Same initial pose, held fixed | +0.489 mm | 100% both feet | 0% both hips |
| Tucked 2, alternating | −218.435 mm | 100% both feet | FL 40.1%, FR 48.1% |

In the alternating trial, average recovery loads were 7.83/7.93 N at FL/FR, exceeding stance loads of 6.60/6.81 N. Actual hip tracking RMS errors were 0.077/0.099 rad. The prescribed lifted toe trajectory therefore did not unload the feet in the dynamic model: the forward recovery remained loaded and is a plausible mechanism for backward propulsion. Correct CAD joint directions and fixed-base FK do not guarantee physical unloading when the chassis pitches, joints deflect and torque saturates. This diagnosis supports checking contact unloading during optimization; it does not establish a unique causal mechanism or a hardware prediction. The synchronized trial was effectively stalled, close to passive drift, rather than a convincing forward gait.

## Three-foot support audit

`support_polygon.py` independently evaluates signed distances of the projected whole-robot COM from three-foot convex hull edges, before and after five seconds of static settling. Positive margin means inside. `support_polygon.json` contains exact poses, toe positions, COM positions, contact counts and margins. These are static necessary conditions, not dynamic balance guarantees.

The settled current tucked pose has COM (0.0252, 0.00647) m in world XY. Removing FL or FR gives point-toe triangle margins of −13.9/−6.6 mm. Using the actual finite-pad contact points instead gives −5.55/+13.79 mm: the current contact geometry cannot support static FL unloading, although FR unloading is geometrically possible. This distinction matters; point feet underestimate the support available from finite pads.

A diagnostic rear-foot target of x=−0.10 m, z=−0.15 m in base coordinates, retaining each rear foot's CAD y-coordinate, gives feasible IK targets approximately RL hip −0.2618, knee −0.6830; RR hip −0.2800, knee −0.7260 rad. With the same front pose, settled toe-triangle margins become +14.3/+22.6 mm, and actual-contact margins +28.1/+36.8 mm. Base height is 0.1676 m. This candidate supplies a stronger geometric basis for testing alternating front-foot unloading; it is not itself a verified gait or hardware-safe calibration.

## Video-only ruler and overlay check

A two-second trial of the published CAD Cartesian gait, with 0.5 seconds settling and front/rear friction 0.8/0.1, was run both with and without video recording. Every returned metric matched exactly, including centroid displacement, work, contact forces, fall state and model/asset/profile/runner hashes. The visual ruler geometries therefore did not change this trial's physics. Comparison data are in `artifacts/cad_validation/video_overlay_comparison.json`; the short movie and six frames are in `video_overlay/`. A rendered frame was inspected: 0.10 m ruler marks and elapsed-time/centroid-displacement overlay are visible and readable.

## Straightness qualification

`classify_long_runs.py` independently classifies available CAD runs using: duration at least 60 s, no fall, positive phase-aligned base/COM and whole-interval COM speeds, absolute final heading change at most 15 degrees, and absolute lateral drift at most max(0.02 m, 20% of forward displacement). Missing heading is not treated as zero. Results in `long_run_classification.json` are a snapshot and can be regenerated as optimization continues; duplicated summary records are not independent repeat runs.

At this audit, the 1.29 cm/s overall-COM candidate `early60_random1` failed straightness (−84 degrees, lateral displacement −0.703 m versus forward +0.709 m). Triangle 02 also failed (−53 degrees). The fastest qualifying existing record was `deep_15_60s`, approximately 0.1033 cm/s phase-aligned base speed, with −10.7 degrees heading change and +0.0158 m lateral drift. These slower qualifying results must not be conflated with faster curved trajectories. Final heading alone does not bound intermediate heading excursions.

The new left/right stroke scale and foot-height balance parameters pass an additional test: analytical CAD FK reproduces the separately requested stance lengths/heights, rear and arm targets remain fixed through forward/reverse/turn commands, and invalid parameter values are rejected. The trajectory test module now has 17 passing tests.

## Yaw force attribution

`yaw_forces.py` independently integrates ground-contact forces and moments about the instantaneous whole-robot COM for the fast curved `early60_random1` candidate. Contact-frame forces are transformed to world coordinates, with sign chosen according to which contact geom belongs to the robot. Positive yaw is counterclockwise about world +Z. Results and per-cycle integrals are in `yaw_force_audit.json`; force traces are in `yaw_forces.csv`.

Across approximately 55 measured seconds, yaw angular impulses were FL −3.756, FR +2.792, RL +0.819 and RR +0.145 N·m·s. Thus the front pair supplied net clockwise moment (−0.964), opposed by the rear pair (+0.964). Rear loading was unequal, but its net yaw moment resisted the observed clockwise turn rather than driving it. Individual cycle integrals show the same persistent front/rear sign pattern. Near-zero total angular impulse is consistent with a sustained turn and nearly equal initial/final angular momentum; it does not mean the heading stayed fixed.

The sign convention is independently checked by momentum conservation: integrated contact force plus gravity matched the whole-robot linear momentum change to less than 0.000087 N·s per axis. Integrated yaw moment matched angular momentum change within 0.00000028 N·m·s. These small numerical residuals support the force transformation and attribution. This is evidence about this candidate and contact model, not proof that changing one stroke parameter will eliminate yaw.

Resolving horizontal forces into the robot's instantaneous heading frame shows FL forward traction impulse 20.96 N·s versus FR 7.72 N·s. The front longitudinal-force yaw term is −1.463 N·m·s; front lateral scrub offsets +0.498. Rear longitudinal and lateral terms contribute +0.301 and +0.663 respectively. Left-front longitudinal traction is therefore the dominant clockwise term in this trial. These horizontal heading-frame values exclude projection of vertical loads caused by chassis pitch. Contact timing, loading and effective loaded stroke—not merely commanded stroke amplitude—need consideration when balancing the gait.

## Independent finalist certification

The later selected `support_balanced/trial_01` candidate supersedes the slower and curved candidates described above. `finalist.json` matches its behavioral fields exactly; only metadata differs. A separate 60-second reproduction in `certify_finalist.py` verified all 85 mesh hashes and model/profile hashes, fixed rear/arm targets and the following measured results:

- Whole-interval centroid speed: **1.951021 cm/s**, from 1.073023 m forward displacement over 54.998 s after settling.
- Phase-aligned base speed: **1.963611 cm/s**.
- Lateral displacement: −0.071217 m; maximum and final absolute heading change: **14.731 degrees**.
- Minimum actual joint-limit margin across all 30,000 physics steps: **0.025784 rad**. No joint-limit constraint was active at any step, independently ruling out reliance on modeled hard stops in this trial.

These values reproduce the saved 60-second metrics numerically. Detailed results are in `artifacts/cad_validation/finalist_certification.json`. The straightness criterion is met but the endpoint heading is close to its 15-degree threshold; this is an open-loop simulation result under the stated friction assumptions, not a robustness or hardware-performance guarantee.

## Final publication and full-suite verification

After stable publication, the complete suite passed **102 tests in 19.21 seconds**. Qt used `QT_QPA_PLATFORM=offscreen`, with dummy SDL drivers; no desktop focus or user-controlled window was manipulated. The actual primary `gaits/cad/forward.json` passes model-specific release construction, downloaded-byte/hash validation and real localhost UDP upload, selection, arm, manual and disarm. Primary and balanced behavioral fields match certified trial 01 and trial 00 respectively. The CAD default gait and home pose match the primary's initial sample.

The final 30-second MP4 was decoded and verified as **900 frames, 30 fps, 960×640**. Its saved gait matches the stable primary behavior. Its recorded displacement 0.479497 m over 24.998 measured seconds gives **1.918142 cm/s** centroid speed; phase-aligned base speed is 1.959825 cm/s. Maximum heading error is 6.994 degrees, the robot remains upright, and the minimum joint-limit margin is 0.025784 rad. The final decoded frame was inspected and its readable 29.97 s / +0.479 m overlay agrees with the measurements. See `final_movie_certification.json` and `final_movie_last_frame.png` under `artifacts/cad_validation/`.

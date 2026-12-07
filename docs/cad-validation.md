# Independent CAD and compatibility validation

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

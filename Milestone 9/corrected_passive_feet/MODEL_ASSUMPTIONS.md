# CAD knee-clearance model v4

`models/cad_clearance` is the separate model `me193-cad-clearance-v4`. Earlier v3 gait traces remain historical: the v3 model omitted interference between the upper and lower leg assemblies. A fast trajectory under v3 can therefore pass its joint-range tests while passing through physical CAD parts. Do not transfer those gaits or describe their speeds as mechanically clearance-qualified results.

Build with `python -m me193.cad.build --variant clearance`. The builder reads the final four-leg exact BRep scan in `artifacts/cad_validation/knee_clearance/knee_clearance.json`, verifies its STEP hash and component ownership, and takes the clear-side endpoint of each interference bracket. It refuses incomplete scans. The matching MJCF, URDF and profile all use these knee limits:

| Joint | Minimum (rad) | Maximum (rad) | CAD-constrained side |
|---|---:|---:|---|
| FL knee | -1 | 0.7208618164062501 | positive |
| FR knee | -1 | 0.6939697265625001 | positive |
| BL knee (`rl_knee`) | -0.45795898437500004 | 1 | negative |
| BR knee (`rr_knee`) | -0.5055786132812499 | 1 | negative |

The scan classifies intersection using a maximum pair overlap threshold of 0.01 mm³. Each detected boundary stores both the clear and blocked angles, overlap volumes and component pair evidence. “Clear” means at or below that numerical overlap threshold, not a measured physical air gap. The unblocked ±1 rad endpoints are the original assumed conservative servo envelope: the scan does not establish clearance beyond them. No manufacturing tolerance or measured servo calibration is implied.

The optimizer must separately enforce at least 0.02 rad actual joint-limit margin throughout a trial. That planning guard is not baked into these model endpoints and is not a measured manufacturing allowance. MuJoCo joint constraints represent forbidden knee interference numerically. The model does not introduce detailed upper/lower contact meshes; stop-force audits remain necessary to reject motion supported by artificial limit reactions. Other pairs of robot parts still need separate collision validation.

The four passive-foot BRep bracket bounds, sole-down initialization, foot meshes, link ownership, masses and inertias are unchanged from v3. Total estimated mass is 2.7189312543621615 kg. There remain ten driven joints and four unactuated foot hinges. Feet use assumed friction 0.8 with torsional 0.005 and rolling 0.0001; the existing nominal 6 V actuator envelope is unchanged. Hip and arm ranges remain assumptions, not new CAD-validated intervals.

Use `initial_sole_clearance_m=0.003` explicitly in matched trials. This initial positioning is a runner argument rather than a mesh edit or an orientation actuator. New optimization and 30/60-second checks must use the v4 model ID and archive model/profile hashes. No old v3 speed is automatically inherited by v4.

`models/cad_clearance/provenance.json` records the exact builder, CAD input, mass assumptions and scan hashes; copies of those small source files are preserved under `models/cad_clearance/sources`. The original STEP stays at its source path and is identified by SHA-256.

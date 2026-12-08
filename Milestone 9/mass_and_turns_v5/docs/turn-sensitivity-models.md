# Turn sensitivity models

These 17 separately identified models are engineering scenarios, not measurements or optimized results. `scripts/build_turn_variants.py` builds them under `artifacts/cad_turn_v2/variants`; `summary.json` lists every case, model ID, mass and output hash. No dynamics trials are run by the builder. The nominal v5 robot has an empty gripper and mass 2.534465 kg.

All models reuse canonical v5 mesh files through a relative `meshdir`. CAD geometry, ownership of existing parts, joint ranges, and actuator count remain unchanged. Each model includes its own profile, component/link manifest and provenance. Input files and the builder are archived once in `variants/sources`. Inertias are reassembled from component tensors with the parallel-axis theorem, then checked against compiled MuJoCo principal-axis tensors and total mass.

| Case | Changed assumption |
|---|---|
| `canopy_300g`, `canopy_500g` | Scale only canopy mass and its COM-centered tensor. The user estimated approximately 350 g; 300–500 g is an engineering bracket, not confidence bounds. |
| `printed_orientation_heavy` | Select each printed part's largest-mass CAD-axis build orientation; transform its derived COM and full tensor into robot axes. Canopy remains anchored to 350 g. Actual print orientations are unknown. |
| `added_hardware_150g` | Add an inertial-only 150 g solid sphere of radius 30 mm at base-local `[0,0,0.12]` m. This is hypothetical missing wiring/hardware, not known nominal mass. |
| `combined_heavy` | Largest-mass print orientations, 500 g canopy, and the same 150 g hardware scenario. |
| `supply_sag` | Reduce the nominal torque limit to 80% and no-load speed to 85%, in both profile/envelope parameters and XML force limits where applicable. This is an unmeasured performance scenario, not a specified battery voltage or electrical circuit model. |
| `foot_friction_05`, `foot_friction_11` | Foot sliding friction 0.5 or 1.1; remaining contact parameters unchanged. |
| `contact_condim4` | Foot contacts use sliding plus torsional friction, torsional coefficient 0.002 m. |
| `contact_condim6` | As above, with rolling friction coefficient 0.0001 m. These coefficients have length units in MuJoCo; they are not all dimensionless. |
| `timestep_001` | Halve integration timestep from 0.002 to 0.001 s. |
| `contact_solref_004_dt002` | Change contact `solref` from `[0.01,1]` to `[0.004,1]`, keeping timestep 0.002 s. The first value is the positive-format time constant in seconds, the second damping ratio. |
| `contact_solref_004_dt001` | The same `[0.004,1]` contact setting at timestep 0.001 s, separating timestep sensitivity from the stiffer contact comparison. |
| `pin_damping_quarter`, `pin_damping_fourfold` | Passive pin damping 0.00025 or 0.004 N·m·s/rad, versus nominal 0.001. |
| `pin_friction_005` | Passive pin friction loss 0.005 N·m, versus nominal zero. |
| `payload_46g` | Add an assumed 46 g solid sphere of radius 21 mm at the arithmetic mean of the three TPE finger COMs, attached to `arm_lower`. This is a hypothetical grasped object, not a measured golfball. The original external CAD golfball stays excluded. |

The added masses have no collision geometry: they test inertial loading without asserting a specific physical object shape or grasp clearance. Exact global placement is recorded in the component manifest; payload placement is also in scenario provenance. Base-local axes follow the CAD-zero robot frame.

Foot geoms have priority 1, so their contact settings override the lower-priority floor settings. Nominal contact dimension is 3: torsional and rolling entries exist in the friction tuple but do not become active until the contact dimension is increased. No scenario adds active torque to passive feet or changes their CAD-derived stops.

Both contact-stiffness cases set every world-body geom and the default geom to the same `solref`, including feet and floor/body contacts. They retain the original solver type, 80 iterations, friction, contact dimensions and geometry. At 0.002 s timestep, the 0.004 s time constant is exactly twice the timestep; the 0.001 s case tests the same requested stiffness with finer integration. These models do not assert that the resulting penetration is physically correct. Measure actual foot penetration, normal loads, body contacts and support geometry in subsequent trials; small body tilt alone does not establish stable foot support.

Run identical frozen commands against these cases before drawing robustness conclusions. Preserve each profile/model hash with measurements. A scenario that improves speed does not establish that the real robot has those properties.

## Separate servo PD uncertainty cases

`scripts/build_turn_pd_variants.py` creates two additional cases in `artifacts/cad_turn_v2/pd_variants`, with an independent `summary.json` using the same case-record structure. It verifies that all canonical model files and the original 17 variants remain byte-identical.

- `servo_pd_half`: position gain 9 N·m/rad and velocity gain 0.35 N·m·s/rad.
- `servo_pd_double`: position gain 36 N·m/rad and velocity gain 1.4 N·m·s/rad.

These multiply both nominal gains (18 and 0.7) by 0.5 or 2. They are engineering scenarios, not measured LX-16A internal controller gains. Scaling both gains does not preserve damping ratio or imply a particular firmware setting. Torque-speed envelope, actuator force limits, timestep, passive pins, contact settings, mass and geometry remain nominal. The builder checks the compiled gain/bias arrays and unchanged physical arrays; no trial results are implied.

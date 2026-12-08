# CAD-derived ME193 model

`models/cad_clearance/robot.xml` is the current MuJoCo model; `robot.urdf` is the corresponding exchange model. Both use the actual component meshes from the supplied SolidWorks AP214 STEP assembly. Mass distribution, friction and actuator behavior still include stated estimates. The source and SHA-256 are recorded in `models/cad_clearance/manifest.json`; exact knee restrictions and their provenance are explained in [the v4 model guide](clearance-model-v4.md). V3 omitted active-knee interference and its performance results are historical.

## Coordinate and assembly conventions

The robot faces its gripper: robot +X = CAD −X, robot +Y (left) = CAD +Z, robot +Z (up) = CAD +Y. This is a rigid, right-handed rotation with meters converted from STEP millimeters. The CAD pose is reproduced at joint q=0; q=0 does not establish a physical LX-16A electrical angle. The complete robot geometry excluding golfball spans approximately 794 × 256 × 317 mm in that imported pose, including the extended arm.

The XCAF parser follows **assembly occurrences and cumulative placements**, rather than counting duplicated STEP product definitions. It identifies 86 leaf occurrences: 85 robot parts and one external golfball, which is excluded from robot geometry and mass. There are exactly ten servo assembly occurrences, each represented by a body, horn and opposed coupler. The Raspberry Pi and IMU subcomponents each share a single complete-board mass; they are not counted again as additional boards.

Four legs each have an actuated hip and knee plus a freely pinned, unactuated foot. Four additional foot axes come from the 4 mm-radius CAD pin bores. Foot mass, inertia, visuals and collision geometry belong to separate child links; total mass is unchanged. Two serial joints carry the arm and three pneumatic TPE fingers. All ten axes are parallel to robot +Y. Axis positions are taken from the 10 mm-radius cylindrical horn surfaces; cylinder-axis directions are normalized to common +Y. The shaft point is projected to the servo's central lateral plane, which does not change its rotation line. Upper and lower lengths and all link offsets remain CAD-specific, including the unequal knee poses on the four legs. The STEP file does not preserve an executable revolute-joint constraint graph, so attachment ownership is inferred explicitly: hip servo stators and mounts stay on the base; the connecting upper bracket carries horn/coupler pieces; knee stators and lower printed legs move together. The manifest records each component's link assignment for review.

Hip ±0.8 rad and arm ±0.7 rad limits remain assumptions around the imported pose. Knee limits now restrict the original ±1 rad envelope using exact adjacent upper/lower solid interference; the four asymmetric intervals are listed in the v4 guide. Foot limits independently come from foot/bracket interference. These ideal-CAD bounds do not establish installed servo zeros or manufacturing allowances. User-facing back-left/back-right correspond to internal `rl`/`rr` names. The file `profile.json` supplies joint neutral positions, bounds, actual leg vectors, named foot contacts and kinematics to the simulator.

## Mass and inertia

Total modeled mass is approximately **2.719 kg** under the current estimates. Battery weight uses the supplied 0.8 lb = 0.362873896 kg. Purchased assembly weights and sources are in `configs/component_masses.json`; see `docs/component-mass-sources.md` for provenance, revision uncertainty and voltage assumptions. Each assembly's known total is allocated across its CAD solids in proportion to volume to estimate center of mass and inertia. That allocation is an approximation for heterogeneous electronics and servos, not measured internal density.

PLA uses density 1240 kg/m³, 40% core infill, four walls and five top/bottom layers at 0.2 mm. A 0.4 mm extrusion width is assumed. Since print orientation and slicer extrusion totals are unavailable, shell volume is approximated as `min(CAD_solid_volume, CAD_surface_area × 1.3 mm)`, with 1.0–1.6 mm bounds reflecting skin/wall thickness. Material volume is `shell + 0.4 × core`. This is explicitly an estimated shell model, not a global 40% density reduction and not an exact offset-volume computation; thin-wall overlap and print orientation can change the answer. Each printed component records its mass range and shell calculation. Actual slicer material volume or a scale measurement should replace it.

The three `pnunet` fingers use **100% infill TPE at the same assumed density as PLA**, as requested. Actual CAD pneumatic cavities remain void; no chamber volume is filled for mass estimation. Their compliance is not modeled: they are rigid visual payloads. The external golfball is not included unless a separate carried-payload scenario is deliberately added.

OpenCascade supplies each solid's exact geometric volume, center of mass and inertia tensor about that center. Tensors are scaled by estimated density, rotated into robot coordinates, and combined within links using the parallel-axis theorem. MJCF and URDF receive the same resulting full mass tensors. The printed shell/infill density is homogenized for inertia; spatial shell/core density is not explicitly integrated. Wires, tubing, fasteners, adhesives and accessories absent from CAD remain unaccounted, as listed in the mass-source configuration.

## Contact and actuation

Visual meshes preserve each CAD part. Collision proxies use a conservative chassis box, upper-link boxes, an arm box and each CAD foot's convex collision hull. CAD-derived joint restrictions represent forbidden adjacent knee and foot interference; detailed contacts between those solids are not simulated. Optimizer qualification rejects stop-supported motion, and selected trajectories receive separate exact-solid pose checks. Fine concavities, arbitrary self-contact and deformable gripper contacts remain simplified. Contact geometry is exported in both formats; engine-specific convex treatment of a mesh may differ.

Foot collision names are `fl_foot`, `fr_foot`, `rl_foot`, `rr_foot`; pin-center IK sites are `fl_toe`, etc.; actual freely rotating foot-centroid sites are `fl_foot_centroid`, etc. Sliding friction 0.8 on all four feet are **unmeasured exploratory assumptions**, not material measurements. Foot priority 1 makes their friction override the ground's default rather than silently taking the greater ground value. Studies may override both values. The current four-leg controller cycles all eight leg motors and holds the arm targets. Each foot rotates on an unactuated hinge with CAD-derived bracket limits; the lower leg does not hold its sole orientation. See [passive foot assumptions](bracket-feet-model.md). Front-only paddle studies from the older model are historical.

Servo supply is 6 V. The model uses a conservative old-manual torque ceiling of 1.471 Nm and records 5.818 rad/s no-load speed, with identified revision uncertainty. The initial MJCF position actuator force cap alone is not a complete torque-speed/thermal model: the experiment runner must apply its configured torque-speed derating and record it. Stall torque is not continuous torque. The profile's gait direction sign describes the paddle generator's sweep convention, not physical servo bus wiring.

## Reproduce or update

```sh
python -m pip install cadquery-ocp trimesh numpy matplotlib
python -m me193.cad.inspect_step
python -m me193.cad.build --variant clearance
python -m me193.cad.preview
```

These commands run from the repository root. OCP 8.0.1.1.0 was used. The current grouping table is specific to this inspected assembly order; if CAD is revised, review the hierarchy, ten horn axes, component ownership and exclusions before rebuilding. `me193/cad/kinematics.py` supplies FK and analytical IK using each leg's actual CAD vectors and imported neutral pose. IK enforces the fixed lateral plane and configured joint limits, selects the nearest branch, and does not claim collision avoidance. Independent URDF-versus-MuJoCo transform and inertia checks should be rerun after any revision.

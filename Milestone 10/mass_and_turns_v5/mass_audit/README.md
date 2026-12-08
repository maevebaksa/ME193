# Printed mass and inertia estimate

`printed_mass_estimate.json` is the current 0.5 mm section integration. Use it only when `complete` is true. Each of its 22 component records provides `mass_kg`, `com_robot_m` and `inertia_com_kg_m2` in global robot CAD-zero axes. The tensor is about that component's own COM; link aggregation must apply the parallel-axis theorem.

The nominal canopy is anchored to the user's approximate 350 g, with a 300–500 g engineering sensitivity bracket. It was not weighed. Unanchored CAD print estimates are approximately 459–494 g. Other purchased assemblies and TPE retain their previous masses. Missing wires, fasteners and tubes are not silently added.

Three CAD-axis orientations are recorded for every print. The default puts the smallest bounding-box extent vertically; actual print orientations are unknown. Sections use 1.6 mm walls, approximately 1 mm skins, 40% uniform core and 1240 kg/m³ PLA. This estimates material distribution, not a slicer's extrusion toolpath.

Analytic polygon, hole and shell/core box checks passed, including the full box inertia tensor. The representative 0.5→0.25 mm refinement changes masses by +0.499% (plate), −0.00684% (unanchored canopy) and +0.00312% (gripper arm). Maximum integrated-solid-volume disagreement with exact CAD is 1.825%; this includes STL tessellation and quadrature differences.

`printed_mass_estimate_1mm.json` is the preceding resolution comparison, not the model input. `implementation_audit.json` independently checks the unchanged v4 component accounting, units, frame transforms, parallel-axis sums and compiled MuJoCo tensors. Scripts are archived beside the results; input and estimator hashes are recorded in the current JSON. The main discussion is `docs/mass-audit-2026-12-08.md` in the repository.

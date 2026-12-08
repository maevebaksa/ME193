# Mass, center-of-mass and inertia audit — 8 December 2026

The existing v4 model has internally consistent mass, COM and inertia calculations. I found no duplicated board/servo mass, unit-conversion error, tensor-frame error or parallel-axis error. The main limitations are uncertain physical masses and the printed-part density distribution. The separate layer-integrated estimate gives a nominal 2.53447 kg, including the user's approximate 350 g canopy anchor. No canonical model or historical simulation was changed by this audit.

## Independently checked implementation

`scripts/audit_mass_properties.py` reads the original CAD occurrence data, configuration, v4 manifest/profile, MJCF and URDF. It recomputes each component tensor, each link COM and parallel-axis sum, and compares the compiled MuJoCo principal-axis representation with the original full tensor. It prints source hashes and asserts that input files remain unchanged.

- The CAD export contains86 occurrences:85 robot components and the excluded golfball. Every robot component belongs to exactly one of15 links.
- Ten physical servo assemblies each receive54g once. Their three geometric pieces share that mass by volume; the housing stays with its stator-side link and the horn/rear coupler move with the bracket. There are30 servo geometry pieces, not30 servos.
- The complete Pi board receives46g across19 imported subparts; the complete IMU board receives1.7g across5 subparts. Their chips/connectors do not each receive another board mass.
- The battery uses the user’s0.8lb =0.362873896kg. Those decimals express the conversion, not scale precision.
- Four foot components belong to the passive-pad links. They are not counted again in the lower-leg mass.
- Original CAD volumes are mm³ and unit-density centroidal inertias are mm⁵. Multiplication by mass/volume gives kg·mm²; multiplication by10⁻⁶ gives kg·m². CAD COM uses10⁻³ to convert mm to m. The CAD-to-robot transform is orthonormal with determinant+1.
- Every component tensor is positive definite and satisfies the principal-moment triangle inequality. Recomputed link tensors match exactly. Compiled MuJoCo tensors differ by at most2.41×10⁻¹⁴kg·m² from the stored tensors. URDF limits are outside this audit, but URDF mass/inertia values also agree.

The old total is2.718931254kg. Its zero-CAD-pose COM is(0.0393312,0.00401423,0.0257559)m in the robot CAD frame, before adding the world spawn-height translation. It is not the COM of a moving or tucked-arm gait. The old PLA estimate is1.520524kg over22 parts; fully solid PLA at the same density would be2.209773kg. Thus the current approximation is68.81% material by total PLA solid volume, not a blanket40% mass multiplier. Five thin servo mounts saturate the old shell-volume cap and are treated as fully solid.

## Sources and component accounting

| Assembly | Count | Existing mass per assembly | Evidence status |
|---|---:|---:|---|
| LX-16A |10|54g|Manufacturer product table; accessory inclusion/revision still needs confirmation|
| Raspberry Pi4 ModelB |1|46g|Official Raspberry Pi publication|
| Adafruit4517 IMU |1|1.7g|Matching distributor; not the larger FeatherWing|
| YYNMOS-4 |1|27g|Matching retailer|
| ZK-JVA-12KX |1|80g|Matching distributor, exact brand/configuration uncertain|
| BusLinkerV2.2 |1|10g|Proxy from another revision; unmeasured|
| DIMINUS6V pump |1|60g|Retailer single-pump value; exact variant uncertain|
| 0520F6V valve |1|18.02g|Matching retailer; voltage-specific mass not separated|
| Battery |1|362.874g|User’s approximate0.8lb|
| TPE pneumatic fingers |3|52.813g combined|CAD material volume,100%infill and PLA-equivalent density per user|

The current manufacturer page lists54g for the LX-16A. It does not establish whether this user’s fitted external horn and rear support coupler are included. Allocating54g over all three modeled pieces is an uncertainty, not a demonstrated double count. The Pi’s46g value is independently supported by its official magazine. [Hiwonder LX-16A](https://www.hiwonder.com/products/lx-16a), [Raspberry Pi4 specifications](https://magazine.raspberrypi.com/articles/raspberry-pi-4-specs-benchmarks).

The user has now confirmed PLA density1.24g/cm³ and fixed0.4mm line width. Four walls imply1.6mm nominal side walls; five0.2mm solid layers imply1.0mm skins. These also match the documented Voron settings, but the robot’s PLA choice and density come from the user, not an assumption that Voron recommends PLA. [Voron print settings](https://docs.vorondesign.com/sourcing.html#print-settings).

The canopy is `part_072`, named `shell`: old mass481.352g, solid-PLA equivalent585.098g. The new user estimate of approximately350g is a useful anchor. Changing that component alone gives2.587579kg total. Use300–500g as an explicit engineering sensitivity bracket, not a measured confidence interval. Do not add a second350g canopy on top of the existing component.

## Known implementation issue versus uncertainty

**Known configurability defect:** `me193/cad/build.py` hardcodes density1240kg/m³, core fraction0.4 and effective shell thickness1.3mm instead of consuming the corresponding `printed_materials` configuration fields. These values currently match the user’s settings, so this is not an arithmetic error in the saved model. Changing only the JSON would not update the printed masses. A new builder should consume explicit estimator output and archive its hash.

**Modeling approximation:** the old shell estimate `min(volume,surface_area×1.3mm)` does not resolve overlapping wall/skin regions, print orientation or shell geometry. It then distributes the resulting mass uniformly through each CAD solid. That preserves the solid centroid and scales its inertia uniformly; it does not calculate the actual denser shell/less-dense core distribution. This can change COM and inertia even when total mass is correct. The purchased assemblies similarly use volume-weighted material density, not measured motor/PCB/internal-cell distributions.

**Missing physical data:** print orientation, exact infill pattern, actual extrusion width variation, top/bottom skin behavior on slopes, servo accessory scope, and small hardware masses remain unknown. Wires, plugs, fasteners, tubing, fittings, adhesive and cooling parts absent from CAD are absent from nominal mass. A separate0–150g added-hardware scenario is defensible as an assumption; it is not a measurement and should specify where that mass is placed.

## Better available-CAD estimate

`scripts/estimate_print_mass.py` computes sections through each printed part, erodes each polygon by1.6mm for walls, and intersects nearby material sections to retain top/bottom skins around changing surfaces. The remainder receives40% density. Polygon holes remain void; shell and core are combined without double-counting their overlap. Exact polygon first/second moments are integrated through layer slabs, including each slab’s finite-thickness inertia. This gives mass, shifted COM and a full tensor rather than just a rescaled solid tensor.

Three CAD-axis build orientations are retained. The default places the smallest bounding-box extent along buildZ, explicitly an assumed flat placement rather than known manufacturing orientation. The estimator caches identical centered meshes; it does not assume that differently rotated copies have identical COM in the robot frame. Small degenerate STL triangles are cleaned in memory, without altering the source CAD or simulation meshes. Section-integrated volume is compared with exact CAD volume; integration refinement quantifies numerical resolution, not manufacturing uncertainty.

The canopy’s integrated material distribution is normalized to350g, scaling its inertia consistently while keeping the derived COM. Other known purchased masses and the TPE instruction remain unchanged. Output component `com_robot_m` and `inertia_com_kg_m2` use global robot CAD-zero axes; each inertia is about that component’s own COM. Link assembly must still apply the parallel-axis theorem. The output records axis alternatives and the unanchored canopy calculation, so the mass anchor is not hidden.

The completed 0.5 mm integration covers all 22 PLA parts in three orientations. Its nominal PLA mass is 1.336058 kg, with 1.198407 kg of unchanged purchased components and TPE, giving 2.534465 kg total. Independent minimum/maximum orientation choices, with the canopy fixed at 350 g, give 2.529635–2.607959 kg. These are engineering alternatives, not a statistical confidence interval.

Analytic rectangle, polygon-hole and shell/core box tests pass, including the box's full centroidal inertia tensor. Refining the default orientation from 0.5 to 0.25 mm changes the plate, unanchored canopy and gripper-arm masses by +0.499%, −0.00684% and +0.00312%, respectively. Slice-integrated solid volumes differ from exact CAD by at most 1.825%, on the canopy; source tessellation and section quadrature both contribute. Convergence is numerical evidence, not proof of the unknown physical print orientation or infill pattern.

The unanchored canopy estimates span 459–494 g across the three orientations, above the user's approximate 350 g. Therefore use a wider **300–500 g canopy sensitivity bracket**, retaining 350 g nominal and treating neither value as a scale measurement. The anchor scales the computed shell/core inertia uniformly; it does not identify where a real print differs from the estimate.

The machine-readable result is `artifacts/mass_audit_2026_12_08/printed_mass_estimate.json`; source hashes and the archived estimator accompany it. Prefer actual slicer material/toolpath integration once print orientations are known, followed by weighing the parts and checking assembled COM. The layer method is a more geometry-aware estimate, not a substitute for those measurements.

## Repeating the calculation

Install the CAD extras and choose fresh destinations to preserve the saved evidence:

```sh
python -m pip install -e '.[cad,sim]'
python scripts/estimate_print_mass.py --step-mm 0.5 --convergence --out artifacts/my_mass_recheck
python scripts/build_mass_model.py --estimates artifacts/my_mass_recheck/printed_mass_estimate.json --out models/my_mass_recheck
```

The current estimator refuses nonempty output folders. This later command-line safeguard does not change the integration method; the exact estimator used for the saved v5 calculation remains in its archived source snapshot with its original hash. Use the full repository for inputs and keep new model/results directories separate from published evidence.

## Consequences for tipping and turning

No mass audit alone establishes tipping stability or a faster turn. Compare fixed gaits under the new versioned mass model, canopy300/350/500g, orientation alternatives and explicitly placed missing-hardware scenarios. Track actual contact-supported COM projection, body roll/pitch, lift, foot slip, actuator saturation and unintended stop/contact support. During a dynamic gait, a static COM inside a nominal four-foot polygon is insufficient; only the feet actually carrying load define the instantaneous support geometry. Do not re-optimize a favorable mass assumption and report it as improved hardware performance.

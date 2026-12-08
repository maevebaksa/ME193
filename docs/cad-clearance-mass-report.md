# ME193 CAD mass budget

Current estimate: **2.719 kg (5.99 lb)**, excluding the external golfball and components absent from CAD. This is a model estimate, not a scale measurement.

| Component group | Count / scope | Estimated mass | Basis |
|---|---|---:|---|
| PLA printed structure | 22 CAD parts | 1520.5 g | CAD solid volume + shell/core estimate |
| LX-16A servos | 10 complete assemblies | 540.0 g | 54 g manufacturer variant; older variant 52 g |
| Battery | 1 | 362.9 g | User supplied 0.8 lb |
| Raspberry Pi 4 | 1 complete board | 46.0 g | Official published weight |
| Adafruit IMU | 1 complete board | 1.7 g | Matching distributor |
| YYNMOS-4 MOSFET module | 1 | 27.0 g | Matching retailer |
| ZK-JVA-12KX converter | 1 | 80.0 g | Matching-model distributor; brand variant uncertain |
| BusLinker V2.2 | 1 | 10.0 g | Estimate from V3.0; weigh actual V2.2 |
| DIMINUS 6 V air pump | 1 | 60.0 g | Retailer single-pump weight; exact variant uncertain |
| 0520F solenoid valve | 1 | 18.0 g | 6 V valve confirmed by user; retailer lists 18.02 g |
| TPE pneumatic fingers | 3 | 52.8 g | Actual CAD solid volume; user specified 100% infill and PLA-equivalent density |
| **Total** | **Robot only** | **2718.9 g** | **Calculated from the above** |

## What the print estimate means

PLA uses 1240 kg/m³ and material volume `shell + 0.4 × core`. Four 0.4 mm-width walls imply 1.6 mm side shells; five 0.2 mm layers imply 1.0 mm top/bottom skins. Without print orientation or slicer totals, the model uses clipped surface area ×1.3 mm as shell volume. Modeled cavities and holes are excluded from the solid volume. Thin-shell overlap and orientation remain approximations; inertia homogenizes density within each printed part.

Using 1.0–1.6 mm effective shells and 1170–1240 kg/m³ PLA density gives **1.299–1.664 kg** for PLA. Holding every other mass fixed gives **2.497–2.863 kg total**. This is a deliberate engineering sensitivity range, **not a confidence interval**; it does not include unmodeled fasteners/tubing/wires or purchased-part uncertainty.

The three soft fingers preserve their pneumatic voids and use the requested TPE 100% infill with PLA-equivalent density. Equal density is a user assumption, not a TPE material datasheet or a mechanical stiffness claim.

## Approximate support balance

After 3 seconds settling at zero CAD joint targets, whole-robot COM is (0.0393, 0.0045, 0.1715) m in the simulation world. Mean front/back foot-centroid x positions are 0.3049 and -0.2776 m. A two-support static moment balance estimates **54.4% of weight on the front pair and 45.6% on the rear pair**, or about 14.5 N front and12.2 N rear.

This uses foot-centroid locations rather than exact pressure centers, and is not a force-sensor measurement or a dynamic load prediction. The fixed-command rear joints can deflect under finite servo stiffness. Static joint gravity generalized forces alone would not equal required support torque because the ground contacts share load; no unsupported motor-capability conclusion is drawn from the mass table.

## Counting and remaining measurements

The CAD contains ten physical servo assemblies, each with three geometry pieces; each receives 54 g **once**, distributed across those pieces by volume. Raspberry Pi and IMU subparts likewise share one complete-board mass. Neither duplicated STEP definitions nor imported chips/connectors create extra whole-board masses. The golfball is excluded unless explicitly modeled as a carried payload.

Weigh or obtain slicer extrusion volume for printed parts, then weigh the actual pump, valve, converter, BusLinker and battery. Add wiring, pneumatic tubing, fittings, screws, adhesives and other parts absent from CAD. Servo horn/coupler allocation assumes the complete 54 g mass covers the represented pieces; weigh accessories if the quoted servo weight excludes them.

Detailed sources and confidence labels: [component mass sources](component-mass-sources.md). Assembly ownership, per-part calculations and full inertia tensors: `models/cad_clearance/manifest.json`. Machine-readable budget and support estimate: `artifacts/cad_clearance_inspection/mass_summary.json`.

The current feet rotate freely on passive pins. Foot-centroid locations are observed after settling, not fixed offsets of the lower leg. The support estimate uses centroid positions rather than actual centers of pressure; it is not a gait performance result.

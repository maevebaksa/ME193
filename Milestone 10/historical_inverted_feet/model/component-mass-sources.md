# Component masses and print assumptions

Research date: December 7, 2026. Machine-readable inputs are in `configs/component_masses.json`. These are catalog masses and explicit assumptions, not measurements of this assembled robot. CAD occurrences determine quantities. Apply a purchased assembly's mass **once**: a Raspberry Pi represented by a PCB plus many chips and connectors still receives one complete-board mass, not a board mass plus independent masses for every imported subpart. A golf ball remains an external task object unless modeled as a grasped payload.

| Complete component | Adopted mass | Evidence and qualification |
|---|---:|---|
| LX-16A servo | 54 g each | Current [Hiwonder specifications](https://www.hiwonder.com/products/lx-16a). Older LewanSoul manual lists 52 g; inspect revision or weigh actual servos. User expects ten; count CAD occurrences. |
| Raspberry Pi 4 Model B | 46 g | [Raspberry Pi official magazine](https://magazine.raspberrypi.com/articles/raspberry-pi-4-specs-benchmarks). Add separately fitted cooling, case and cables only if present. |
| Adafruit LSM6DSOX + LIS3MDL breakout, 4517 | 1.7 g | Matching [Gotronic distributor specification](https://www.gotronic.fr/art-module-9-dof-lsm6dsox-lis3mdl-ada4517-31752.htm). [Adafruit's product page](https://www.adafruit.com/product/4517) establishes the small breakout identity; this is not the larger FeatherWing 4565. Packaging weight is inappropriate. |
| YYNMOS-4 MOSFET module | 27 g | Matching model in [Evalm listing](https://evalm.com/products/8500107); complete board including fitted terminals. Manufacturer mass not independently established. |
| ZK-JVA-12KX converter | 80 g | Matching model in [Guanghua Electronics listing](https://shop.cpu.com.tw/product/57382/info/), dimensions 82 × 52 × 32 mm. Confirm Yeeco's installed version includes the same display/heatsink assembly. |
| BusLinker V2.2 | **10 g estimate** | V2.2's [manufacturer manual mirror, page 10](https://engineering.purdue.edu/477grp4/Files/refs/motors_manual.pdf) identifies its 25 × 40 mm board but gives no verified mass. The [V3.0 manufacturer manual](https://wiki.hiwonder.com/projects/BusLinker/en/latest/docs/1_BusLinker_V3.0_Servo_Debugging_Board_User_Manual.html) specifies 10 g; using it for V2.2 is explicitly a different-revision proxy. Test 5–20 g until weighed. |
| DIMINUS DC 6 V mini air pump | 60 g provisional | [Matching-brand retailer](https://www.retailmarket.net/products/diminus-dc-6v-mini-air-pump-motor-diy-and-replacement-accessories-best-for-aquarium-tank-oxygen-circulate-4-pack/) specifies a single pump at 60 g and a four-pack at 240 g. [A second four-pack listing](https://www.desertcart.com.eg/products/41578500-diminus-dc-6v-mini-air-pump-motor-diy-and-replacement) identifies DS002A. The CAD `v1` name does not establish that exact revision. Test 40–100 g until confirmed. |
| 0520F 6 V solenoid valve | 18.02 g provisional | [BUY360's matching model listing](https://www.buy360.com.tw/product.asp?Gid=6420594) gives 18.02 g and 6/12/24 V variants. Its mass is not separated by coil voltage; test 12–30 g until weighed. **0520F identifies the valve**, not the pump. |
| Battery | 362.873896 g nominal | User supplied 0.8 lb; 0.8 × 0.45359237 kg/lb. The conversion digits do not imply that the original weight was measured to this precision. |

Sensitivity ranges above are engineering scenarios, not manufacturer tolerances or statistical confidence intervals. Fasteners, tubing, wires, added fittings, adhesive and cooling hardware require their own measured or explicitly estimated contributions. Avoid adding a servo horn twice if the vendor mass already includes it; the accessible source does not clearly resolve accessories.

## LX-16A actuator evidence is revision dependent

The current [Hiwonder product table](https://www.hiwonder.com/products/lx-16a) reports 17 kgf·cm at 6 V and 20 kgf·cm at 7.4 V, with 0.14 s per 60° at 7.4 V. The [older LewanSoul manual, page 2](https://images-na.ssl-images-amazon.com/images/I/91DLnW8nTnL.pdf) reports 15 kgf·cm at 6 V, 17 kgf·cm at 7.4 V, and 0.18/0.16 s per 60° respectively. These materially different figures must not be silently combined as though they describe one measured unit. The JSON preserves both source variants.

For an initial conservative older-model reference at 6 V, 15 kgf·cm converts to 1.4709975 N·m and 0.18 s/60° converts to 5.8177642 rad/s. These are limiting values at different operating points, not simultaneous continuous performance. A useful motor model needs a torque-speed envelope and eventually measured loaded speed, supply voltage, current/thermal behavior and gearbox friction. Catalog stall torque is not a sustainable gait torque. Do not present a fixed full-torque motor running at no-load speed as hardware validated.

## PLA: 40% infill is not 40% of total part mass

The user confirmed 0.2 mm layers, four walls, five top and five bottom layers, and 40% infill. These match [Voron's published print settings](https://docs.vorondesign.com/sourcing.html). Assume the same source's forced 0.4 mm extrusion width until the actual slicer profile is supplied. This gives approximately 1.6 mm side walls and 1.0 mm top/bottom skins. The user's robot material is PLA; Voron's structural-printer material recommendation is ABS/ASA, so copying the process settings does not turn it into a Voron-endorsed PLA structural specification.

Use solid PLA density **1240 kg/m³ as an explicit generic assumption**, then replace it with the actual filament datasheet or measured extrusion density. A [Polymaker PolyLite PLA material sheet](https://polymaker.com/wp-content/tech-docs/PolyLite_PLA_PIS_EN_V1.1.pdf) gives 1.17–1.24 g/cm³; that is evidence for density variability, not identification of this user's filament.

For a shell/core estimate, compute `mass = density × (V_shell + 0.40 × V_core)`. The volumes partition the actual printable CAD material, excluding modeled holes and pneumatic cavities. Narrow arms, thin plates and small ribs can be nearly solid because opposite shells meet. Multiplying the whole CAD volume by 0.40 loses that material and can substantially understate mass.

Prefer slicing each part in its intended print orientation with the stated profile and reading **object extrusion volume or object mass**, excluding removed support/brim/waste. A mesh approximation should use per-layer polygon offsets to reserve four perimeters and five solid top/bottom layers, then apply infill only to the remaining interior. Print orientation changes this partition. For a simple solid box only, an approximate core is `max(L−2tw,0) × max(W−2tw,0) × max(H−2ts,0)` with side shell `tw=1.6 mm` and each horizontal skin `ts=1.0 mm`; that box shortcut is unsuitable for arbitrary hollow CAD.

Mass-correcting a uniform-density CAD inertia tensor preserves its uniform mass-distribution assumption. Better inertias integrate shell/core voxel masses or slicer-derived deposited volume, transform each component's centroid/inertia into its link frame, and combine using the parallel-axis theorem. A catalog board mass can be distributed over its CAD geometry as an explicit inertia approximation; never claim that its hidden copper/components were measured.

## TPE soft gripper

The user specified **TPE, 100% infill, with density assumed equal to PLA**. Accordingly use 1240 kg/m³ times the modeled solid TPE material volume. Preserve designed pneumatic voids: 100% infill fills printable material regions, not the chamber's air volume. Equal density is a user-directed modeling assumption, not a verified TPE material property. It does not imply PLA stiffness; rigid-body locomotion can use its mass and inertia, while pneumatic deformation requires a separate compliant model and calibration.

# CAD-derived passive foot limits and gravity alignment

These foot constraints remain unchanged in the current v4 model. V4 also adds active-knee interference limits; use [the current model guide](clearance-model-v4.md) for current performance and controller compatibility. V3 gait speeds below are historical because they omit that knee constraint.

The foot was not exported upside down. Its CAD sole is the plane18.5mm below the pin with outward local normal[0,0,-1]. Each16.3117g foot has its center of mass10.5471mm below the pin, so gravity naturally restores its sole-down orientation (maximum gravity torque approximately0.00169Nm). No orientation motor or spring is added.

The v2 simulation omitted foot-to-lower-bracket interference and initialized each passive angle at zero after changing the leg angles. Independent replay found the back-right foot flipped after0.130s and back-left after0.466s, remaining inverted for nearly the whole trial. Those locomotion results are historical, not the corrected robot's performance.

The v3 model `models/cad_bracket`, ID `me193-cad-bracket-v3`, adds angular stops derived from the actual STEP solids. `me193/cad/foot_clearance.py` loads XCAF occurrences with their placements, rotates each foot about its measured4mm bore, and intersects it with the adjacent `legsingleservo` solid using OpenCascade BRep Boolean operations. Neutral overlap is zero for all four. The connected clearance interval around CAD neutral is located by5degree steps, then14bisections. Collision means intersection volume above0.01mm3; the clear side of the boundary is used, with no invented angular guardband.

| Foot | Lower relative angle | Upper relative angle |
|---|---:|---:|
| Front left | -116.1844 deg | +63.8156 deg |
| Front right | -114.5337 deg | +65.4663 deg |
| Back left | -79.0396 deg | +100.9604 deg |
| Back right | -75.3329 deg | +104.6671 deg |

Angles are relative to the imported CAD foot orientation, about robot+Y. They are ideal geometry-derived interference limits, not measurements of printed tolerances or joint compliance. Exact contact is approximated by MuJoCo passive hinge limits with its soft constraint solver; no physical pad/shank deformation is modeled. URDF effort0 marks these joints unactuated; the exchange-format velocity1000rad/s is permissive metadata, not a measured physical limit. The simulator imposes no passive velocity controller.

Independent checking reloaded the exported BRep solids and used a separate transform implementation. At0.1degree inside and outside all eight boundaries it confirmed clear and intersecting geometry respectively, with solid volumes matching the original manifest. Evidence is in `artifacts/cad_foot_clearance/clearance_scan.json` and `artifacts/cad_validation/cad_interference_verification.json`; `cad_angular_limits.png` shows foot/bracket projections at the limits. Projection overlap alone is not the collision test: full3D solids determine interference.

At startup only, passive angles are initialized as minus the two leg angles so soles face down, provided this lies inside the measured bracket range. Invalid initial poses are rejected. After that, each foot responds freely to gravity, inertia and contacts within its CAD bounds, with zero actuator torque and unmeasured numerical damping0.001Nm s/rad. No orientation correction is applied during motion. The all-grippy scenario uses estimated sliding friction0.8 on all four feet.

All v3 search results require no inverted feet throughout settling and motion, in addition to active motor margin, uprightness and directional gates. Passive bracket contact is a modeled physical interaction and is distinct from exploiting assumed active motor stops.

Rebuild:

```python
from me193.cad.build import build
build(out='models/cad_bracket', passive_feet=True,
      foot_stop_scan='artifacts/cad_foot_clearance/clearance_scan.json')
```

The rendering and full per-link/per-joint URDF excerpts are in `artifacts/cad_bracket_inspection/slide_assets`. All15links and14hinges are represented; only10hinges have motors. The complete-model image is `complete_robot.png`. The model retains the same2.718931254kg estimated total mass and exact CAD visuals. Active motor ranges remain assumed software limits pending physical calibration; the four passive ranges alone derive from the interference scan.

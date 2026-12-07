> **Historical v2 model.** Its unrestricted hinges omitted bracket interference and allowed inverted rear feet. Use [the bracket-limited v3 model](bracket-feet-model.md). The old descriptions below document superseded assumptions.

# CAD model with freely pinned feet

The user confirmed that each bottom foot rotates freely on its pin. The corrected model is `models/cad_passive`, model ID `me193-cad-passive-v2`. The earlier `models/cad` remains a historical rigid-foot model; its locomotion results do not establish performance of this robot.

The four foot bores have 4 mm radius in the STEP geometry. Each bore is coaxial with the corresponding lower-link distal cylinder. The pin axes transform to robot +Y. Four separate foot bodies now carry their complete CAD visual, contact hull, mass and inertia. The robot retains ten actuated joints and gains four unactuated continuous hinges. Total estimated mass remains 2.718931254 kg; no foot mass is counted twice.

The passive hinges have zero commanded torque, zero spring stiffness, zero friction loss and zero added armature. Small numerical damping of 0.001 N m s/rad is an explicit unmeasured assumption. No angular stops are invented. Physical pin friction, clearance, angular interference with the shank and pad deformation are not established by this model. The retained collision proxies do not model foot-to-shank interference. These limitations require physical inspection or measurements for hardware prediction.

In `profile.json`, `passive_joints` lists each CAD source bore, axis and anchor. IK now targets the **pin center**, the endpoint controlled by the two leg motors. The `*_toe` sites are retained as API names for these fixed pin-center sites; `*_foot_centroid` sites move with the passive foot. Constant planned pin height does not mean constant sole height or verified contact unloading. The old centroid vectors are retained only as nominal geometry metadata.

Rebuild headlessly with:

```python
from me193.cad.build import build
build(out='models/cad_passive', passive_feet=True)
```

Full URDF snippets and highlighted link/joint pictures are in `artifacts/cad_passive_inspection/slide_assets`. The pin highlights were visually inspected. Corrected gait studies use separate artifact directories and must not be combined with historical rigid-foot speed claims.

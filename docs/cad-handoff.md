# CAD handoff

The supplied STEP assembly is now in `cad/me193robot.STEP`. Its current output is `models/cad_clearance`, with ten motor joints, four freely pinned feet, and CAD-derived foot/knee interference limits. Keep future revisions in `cad/` with their revision names. Include separate moving components and joint axis/origin information; do not fuse the assembly into one mesh. See [the current model](clearance-model-v4.md).

Needed for the physical model: units, FL/FR/BL/BR orientation, hip and knee axes, arm axes, zero pose, motor travel/direction and gear ratios, measured link masses or material densities, payload and tubing mass, foot contact material, and photographs of the real build. STEP alone generally does not encode servo calibration or actuator limits.

The provisional simulator generates URDF and MJCF from a dimensional specification. For final CAD: export one visual mesh per rigid link, simplify collision geometry, extract mass/center of mass/inertia with units checked, define link/joint transforms, attach actuator limits, then validate geometry and static pose before optimization. Change the model ID to invalidate provisional gaits. Recheck the motor mapping wizard and low-speed supported tests before floor locomotion.

MuJoCo remains the dynamics engine. URDF is included for exchange and the assignment; MJCF retains the free base, environment, contacts, and actuator settings needed by the simulation. See [MuJoCo modeling documentation](https://mujoco.readthedocs.io/en/stable/modeling.html).

The user prepares the assignment decks. Exported measurements, videos, charts, and annotated URDF material are evidence inputs, not claims about final physical performance. Portfolio/discussion-board posts and their screenshots remain user submission steps.

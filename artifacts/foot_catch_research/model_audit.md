# Passive-foot catch model audit

Audit date: 2026-12-09. Read-only inspection of existing source models and runners;
no robot connection, physical commands, or changes to existing models.

## Recommended baseline

Use `models/cad_mass_v5/robot.xml` and its `profile.json` for new dynamic studies.
The v5 total is 2.534465 kg, using the layer-integrated printed-mass estimate and
the owner's approximate 350 g canopy anchor. The earlier `cad_clearance` total
is 2.718931 kg. Both remain estimates; wire, adhesive, tubing, fastener and new
rubber-pad mass are not measured/included. Preserve old artifacts unchanged.

The v5 FL foot is 15.663 g, with inertial COM approximately 9.456 mm below the
pin. This differs from the older 16.312 g / 10.547 mm figure. The old nominal
`foot_centroid` site persists in v5: use the inertial COM for physical righting
calculations, not that site. Maximum gravity righting moment is only about
0.00145 N m under the v5 estimate.

## What existing collision geometry can and cannot do

- Each foot has one collision mesh with uniform sliding friction 0.8. There is
  no explicit rubber pad, rubber thickness, ribbed tread, overhang or edge band.
- Standard MuJoCo mesh collision uses the convex hull. A visual STL's concave
  lip or recess is not necessarily a corresponding collision feature.
- Lower-leg bracket/servo meshes (`part_040_visual`, etc.) have `contype=0` and
  `conaffinity=0`. The lower body has no separate active bracket collider.
- There are no explicit lower-leg/foot contact pairs or `filterparent` override.
  Parent-child collision filtering also prevents ordinary adjacent-body
  collision from reproducing an ankle-bracket catch.
- Pin ranges encode the precomputed STEP interference intervals as smooth
  joint stops, with damping 0.001 N m s/rad, zero stiffness and zero dry friction.
  A stop is not a mechanical hook or a latched/wedged state.
- Default `condim=3` supplies normal plus two sliding constraints. The provided
  torsional and rolling friction values have no effect unless contact dimension
  is increased to four or six. Do not silently change this for a better score.

Thus the current model can reproduce ground-induced foot pitch, edge support
and slipping, but cannot establish that the observed physical bracket/pad
catch-and-lock mechanism has been reproduced. Sustained loaded tilt alone must
be labeled as an edge-tipping surrogate, not verified mechanical entrapment.

## Pad-coverage experiment

Use separate named friction regions/contact geoms, or explicitly classify each
ground contact by its point in the foot frame before applying friction. Keep
the high-friction central sole fixed between full-edge and trimmed-edge trials;
only change the front edge band's coefficient/extent. Changing the whole foot's
friction does not test trimming the front pad. Pad thickness, edge extent and
coefficients are unknown and need a declared sensitivity range. Added geoms
must not introduce overlapping constraints or silently change inertial mass.

To claim an actual bracket catch, first identify the physical contact surface,
then add verified convex decomposition/primitive collision pieces and explicit
adjacent-body pairs. Never enable a whole concave visual bracket's convex hull
blindly: it may fill the opening around the pin and create false interference.
Keep such an assumption separate from the rigid-stop baseline.

## Actuator and controller fidelity

The newer `me193/sim/timed_runner.py` supports 20 ms timed reference hypotheses;
`previous_reference` is its default. Existing model gains are kp=18, kv=0.7.
Available torque is reduced at each step by the conservative symmetric linear
6 V envelope, with stall torque 1.4709975 N m and no-load speed 5.8177642 rad/s.
These are not identified servo firmware or thermal models. Preserve the gains
and envelope, and report errors relative to the timed reference plus endpoint
errors separately.

Both existing runners limit each joint independently. The current hardware
runtime uses coordinated foot-space slew for outward-v2 trajectories. Match
the new implementation using actual dry-run `RobotRuntime` emitted targets or
the shared `slew_foot_targets`, then convert outward coordinates to CAD joints.
The reference mapping is `scripts/audit_physical_pose.py:cad_pose` hypothesis B.
Do not merely change model IDs: front/rear angle references differ. Apply the
saved gait speed scale (currently 0.25) to both phase and target slew.

## Useful trial evidence

Record per-foot sole pitch/sign, pin angle, ground contact point in foot frame,
normal/tangential force, time on toe/edge under load, time to return sole-down
after unloading, pin-stop activation, and any bracket-contact force. Separate
loaded toe tipping from airborne inversion and from long-lived entrapment.
Also record body roll/pitch, non-foot contacts, displacement, 6 V tracking and
reserve. Reject speed improvements purchased by persistent edge support.

A candidate avoiding all surrogate tip events is promising under its assumptions,
not a demonstration that the real clipping geometry cannot catch. First try to
reproduce the already-failed physical crawl and trot with the same model and
pad settings before trusting a replacement gait.

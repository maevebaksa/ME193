# Free foot pin with firm end stops

The intended mechanism remains an unpowered, freely moving pin joint. Two bumpers
limit total travel to 60 degrees, nominally 30 degrees either side of the foot's
sole-flat position while the robot is in Stand. There is no centering spring,
angle motor or world-leveling constraint. Reference offsets differ by leg in CAD;
see `hard-stop-clearance.md` before interpreting model angles.

The simulation uses fixed unilateral joint constraints, not position/velocity
clamping. A 0.25-degree activation margin begins the numerical response just
inside each endpoint. Stop time constant is 1 ms, physics timestep 0.5 ms, and
impedance 0.9999. Overtravel and limit reaction are measured at every physics
step, including settling. Refinement uses 0.25 ms at the same time constant.

This is a near-rigid walking-load approximation, not a literal rigid bumper
contact shape. The original recovered gait showed zero observed overtravel in
12-second trials at both steps. Its speed, tilt and tracking closely matched.
Peak impact reaction did not converge sufficiently to size a printed bumper.

Additional artificial impact tests at the actual foot's small inertia showed
1.4–4.9 degrees of transient overtravel with the search solver parameters when
driven into the stop at unrealistically high angular speed. Much finer steps
and stiffer constraints were needed to reduce those impacts below 0.1 degree.
Therefore zero overtravel in a walking trial is evidence for that trial only,
not a universal rigid-impact guarantee. The actual printed bumper stiffness,
strength, fasteners and rubber interference are not verified by this study.

The saved bare-foot/shank CAD intersection scan puts the entire proposed stop
range at least 15.6 degrees inside the old interference boundaries. Added rubber
is absent from that scan. A physical bumper must engage before the observed
catching orientation and retain clearance for the new gait; a CAD-only angular
margin cannot establish the real rubber clearance.

## Optimization

`scripts/optimize_hard_stop.py` uses seeded random search and hill climbing. It
varies stride, lift, stance height, outward reach, duty, frequency and fore/aft
weight shift. New proposals keep the ideal sole-flat pin path at least two
degrees inside the fixed stops. They must also pass 6 V motor reserve, tracking,
body tilt, loaded foot tilt, travel and forward-speed gates. No threshold is
relaxed if all candidates fail.

The exploratory `search_v1` retains the old gait as a baseline candidate even
though its ideal flat-foot path conflicts with the new stops. `search_v2` also
requires the planning margin when selecting the best candidate, so it cannot
win by continually demanding motion through a bumper. Both preserve their own
results. Longer tests and timestep refinement are recorded separately. No gait
is installed onto the Pi by these scripts.

## Prototype guidance

Use removable or shim-adjustable bumpers with broad contact faces. Keeping the
pin free is essential. These experiments do not provide a validated wall
thickness or material-strength specification. With the chassis supported,
check the complete allowed travel, rubber clearance and Stand position before
loading the prototype. Stops should prevent entry into the caught configuration,
not merely stop further rotation after the foot has already hooked.

MuJoCo solver reference: https://mujoco.readthedocs.io/en/stable/modeling.html

> **Superseded rigid-foot study.** These results use the earlier fixed-foot model and do not predict the physical robot with freely pinned feet. Use [the corrected model](passive-feet-model.md), [Milestone 9](../Milestone%209/START_HERE.md), and [Milestone 10](../Milestone%2010/START_HERE.md) for current assignment evidence. Old data is retained only for reproducibility; do not present its speeds as corrected-model results.

# Front-leg doggy paddle

`me193.sim.paddle` creates a **front-leg-only** gait. Both rear hips and knees remain at a configurable support pose; both arm joints remain at a fixed pose. In the simulation those fixed targets are actively held by actuators, not assumed to be unpowered joints. A rear leg that slips or is back-driven can still move physically even when its target is constant. This module generates a candidate trajectory; it does not assert that it makes this robot move forward until the actual CAD model is simulated and measured.

The module depends only on the Python standard library, so the same sampler runs on the Pi and in MuJoCo. `make_paddle_gait(profile, parameters=None, mode='alternating', rear_pose=None, arm_pose=None)` returns the normal schema-version-1 gait plus a `paddle` descriptor. `sample_paddle(gait, t, command='forward')` returns joint radians; shared gait validation/sampling dispatches to this implementation. Consumers must preserve and recognize the descriptor: interpreting only the bounding sinusoid fields would produce a different motion.

## Stroke and support

The front hip sweeps smoothly from one end of its range to the other during the stance fraction. The knee stays at its contact angle throughout that stroke. During recovery the hip returns while a smooth knee bend lifts the foot. The hip uses cubic smoothstep; the knee uses a squared sine. Both position and velocity are continuous at stance/recovery boundaries and cycle wrap. These are joint-space strokes: actual contact and toe clearance depend on the CAD geometry, stance pose and floor.

Default exploration parameters are frequency 0.7 Hz, hip stroke 0.35 rad **peak-to-peak**, knee recovery excursion 0.30 rad, and stance duty factor 0.65. `alternating` offsets the right front leg by half a cycle; `synchronized` gives both legs the same phase. Backward reverses trajectory time; left/right reverse the corresponding inside front leg. Turning behavior is exploratory and must be measured, especially while the rear contacts drag.

`rear_pose` maps any of `rl_hip`, `rl_knee`, `rr_hip`, `rr_knee` to absolute model radians. `arm_pose` similarly maps `arm_l`, `arm_r`. Unspecified fixed positions use the profile neutrals. These are constant for the entire gait. The generator does not plan a safe transition into a support pose; home and establish the chosen stance before locomotion, with hardware torque and collision limits checked. A gait change remains a disarmed action in the runtime.

## Model profile and CAD signs

The profile contains `model_id` and all ten `joints`, each with `neutral_rad`, `direction`, `min_rad`, `max_rad`. No physical axis or zero is inferred from its leg name. `direction` here maps the conceptual trajectory into the model joint coordinate, and is separate from the serial servo's calibration direction.

The exact hip equation is `q = neutral + direction × stroke/2 × sweep`, where `sweep` moves from +1 to −1 during stance. Thus if increasing CAD hip angle moves the toe backward, choose **hip direction −1** to increase angle during the power stroke. The knee equation is `q = contact + direction × lift × sin²(π × recovery_fraction)` during recovery, and `q=contact` during stance. Choose the knee sign that lifts the toe. Mirrored CAD frames can require different signs; inspect forward kinematics or a rendered slow cycle before assigning them. Profiles must specify limits and all extrema are checked before a gait is produced.

The initial CAD agent's proposed reference is zero radians at the assembled pose, +Y joint axes, front hip sign −1 and knee sign −1 for these equations. Proposed relative limits are hip ±0.8, knee ±1.0 and arm ±0.7 rad. These are **model assumptions pending physical calibration**, not permission to command those full ranges on hardware. The rear CAD contacts differ in height; tune a fixed support pose from the actual model rather than assuming that all zeros produce balanced contact.

## Six-volt motors and tuning

The user confirmed a **6 V servo bus**. `configs/component_masses.json` retains source discrepancies and uses the older LewanSoul 6 V reference: 1.4709975 N·m torque limit and 5.8177642 rad/s no-load speed. Neither is a measured continuous operating rating. Do not use 7.4 V performance for this robot, or assume stall torque is available at no-load speed.

`speed_bounds(gait)` reports analytic maximum **commanded** joint velocities. Hip peak speed is `1.5 × stroke × frequency / min(duty, 1−duty)`, and knee peak speed is `π × lift × frequency / (1−duty)`. A longer power stroke fraction leaves a shorter, faster recovery; increasing frequency, lift or stroke can demand unattainable motor velocity. Tune below loaded motor capabilities and enforce torque-speed constraints in the simulator. The default maximum target velocity is approximately 1.885 rad/s, below the catalog no-load figure but not proof that the loaded mechanism can track it.

Start with a slow cycle and verify contact, direction and knee clearance. Adjust the rear support pose to keep the body supported without forcing the front toes off the floor. Then explore duty factor, stroke and lift together, scoring forward centroid displacement over settled cycles and rejecting falls or excessive rotation. Compare alternating and synchronized strokes. Report energy, actuator effort and impacts alongside speed rather than choosing a trajectory solely because it exploits an optimistic contact model.

## Contact assumptions

`FRICTION_SCENARIOS` contains exploratory MuJoCo sliding/torsional/rolling coefficients:

| Scenario | Front foot | Rear support |
|---|---|---|
| Equal contact | 0.8 / 0.005 / 0.0001 | 0.8 / 0.005 / 0.0001 |
| Rear sliding | 0.8 / 0.005 / 0.0001 | 0.25 / 0.005 / 0.0001 |
| Rear low drag | 0.8 / 0.005 / 0.0001 | 0.1 / 0.005 / 0.0001 |

These values are unmeasured sensitivity cases, not material specifications. They do not establish that rear contacts actually slide readily on the intended floor. In MuJoCo, applying a smaller rear-geometry friction value alone may not yield that contact coefficient if the floor's mixing rules dominate; verify resolved foot-floor contact parameters or use explicit contact pairs. Keep an equal-contact baseline and report the selected environment with results. The robot's TPE gripper density assumption does not identify the feet's friction.

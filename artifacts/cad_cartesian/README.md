# CAD Cartesian front-paddle experiments

These are actual MuJoCo trials of the CAD-derived robot. Both rear joints on each leg and both arm joints have constant commands throughout each gait; only the front legs follow the planned path. Fixed commands can still deflect under the finite actuator model. All friction and servo-dynamics assumptions remain simulation estimates.

The first joint-space and shallow Cartesian candidates mainly rocked or moved backward. Planning a level stance did not guarantee that the **actual** toe lifted during recovery: support loads, actuator saturation and body movement affected tracking. The search therefore explored a more folded front posture and a fixed rear support pose closer to the body. The analytical IK uses the actual CAD vectors, and the resulting joint trajectories are stored as portable, periodically interpolated data frames.

The initial Cartesian family swept frequency 0.2/0.4/0.6 Hz, 20/40/60 mm strokes, 10/20/30 mm lifts and rear friction 0.1/0.25. After 25 consistently backward trials the remaining initial grid was deferred in favor of posture and support-geometry changes. Files `trial_*.json`, `tucked_*.json`, `support_*.json`, `deep_*.json` and `triangle_*.json` preserve actual tested candidates; missing grid combinations must not be counted as completed experiments. Point-support barycentric checks in `triangle_*.json` are pose-specific static approximations, not dynamic stability guarantees.

Current pre-optimization candidate `triangle_02.json` uses:

- Alternating front cycles, 0.3 Hz; 40 mm stance stroke, 20 mm recovery lift, duty factor 0.65.
- Front hip neutral +0.03 rad and knee neutral +0.735 rad, relative to CAD pose.
- Rear foot-centroid x target −0.08 m at each rear leg's original CAD height, solved once by IK and then held fixed.
- Front sliding friction 0.8 and rear sliding friction **0.1**, not measured coefficients.
- A 1 rad/s target slew limit and the configured conservative 6 V torque-speed envelope.

Its 60-second trial with five seconds settling measured **0.71268 cm/s phase-aligned base speed** and **0.70695 cm/s whole-robot centroid speed**, upright. The recorded metrics are in `triangle_02_slew1_60s/metrics.json`. Raising target slew to 2 rad/s gave the same result for this candidate, so no higher slew is required. This is a best-tested candidate at this stage, not a global optimum; later optimization may supersede it.

The same geometry with rear friction 0.25 moved backward in its 18-second test (`triangle_03.json`). Therefore the positive result is conditional on very low rear drag. Changing friction is not a verified hardware modification. Rendered folded poses also show tilted foot contact; the simulator treats each full convex foot as one contact material. Actual pad placement, joint clearance and safe servo limits need hardware confirmation.

`best_30s/` contains the corresponding longer video/frames and telemetry. After successful verification, its portable trajectory is saved as `gaits/cad/ik-paddle.json`. Reproduce the candidate with explicitly matched simulation conditions:

```sh
python -m me193.sim run --gait gaits/cad/ik-paddle.json --model models/cad/robot.xml --duration 60 --settle 5 --slew 1 --friction-scenario rear_low_drag --out artifacts/cad_cartesian/reproduction --video
```

`me193/sim/cartesian_paddle.py` provides `make_cartesian_paddle(...)` for new data trajectories. Keyframe interpolation and runtime slew behavior are shared with the controller/robot protocol. Rear/arm samples are constant, and each gait's conservative joint envelope covers all keyframes. Hardware remains disarmed and uncalibrated by default; simulation success does not enable it automatically.

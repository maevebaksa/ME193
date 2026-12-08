# MuJoCo gait laboratory

For the actual STEP-derived robot, use [the corrected v4 model](clearance-model-v4.md) and [four-leg study](four-leg-gaits.md). Current PowerPoint assets are in [Milestone 9](../Milestone%209/START_HERE.md) and [Milestone 10](../Milestone%2010/START_HERE.md). The generic CLI examples below describe the original provisional model; they do not rebuild the final robot. `python -m me193.cad.build --variant clearance` builds the current CAD model. `scripts/optimize_cad_clear_lift.py` implements its recorded random-search, hill-climber and CEM comparison; read the [study manifest and notes](../artifacts/cad_lift_search/cad_filtered_optimizer/STUDY_NOTES.md) before reproducing it. Additional pattern and arm comparisons have separate outputs and budgets.

The current portable schema supports sampled trajectories as well as sinusoids. CAD pin-center IK generates the sampled commands used by both simulator and robot. The v4 joint limits come from `models/cad_clearance/profile.json`; the provisional dimensions, limits and optimizer details below do not describe that model. Replaying current commands:

```sh
python -m me193.sim run --model models/cad_clearance/robot.xml --gait gaits/cad-clearance/four-leg-fast.json --duration 60 --settle 5 --initial-sole-clearance 0.003 --out artifacts/my-v4-replay
```

This page documents the original provisional demonstration. For the supplied final STEP robot, use [CAD model](cad-model.md), [CAD assignment evidence](cad-assignment-evidence.md), and [doggy paddle](doggy-paddle.md). Do not use the old model's speeds as predictions for the CAD robot.

This is a **provisional**, dimensioned quadruped, not a CAD-derived claim about your robot. Four legs have two revolute joints each; two additional revolute joints position an arm carrying a soft pneumatic gripper. The gripper is represented as a rigid payload; air flow, soft deformation, grasping contact, wire compliance and servo electronics are not modeled. Internal `rl`/`rr` joint names mean back-left/back-right (BL/BR). `arm_l`/`arm_r` are legacy identifiers for shoulder/elbow, not two gripper motors.

## Install and run

Install the project simulation extras (or `python -m pip install mujoco numpy matplotlib imageio imageio-ffmpeg pytest`). From the repository root:

```sh
python -m me193.sim model
python -m me193.sim run --pattern trot --duration 8 --video
python -m me193.sim optimize --iterations 100 --seeds 0 1 2 --duration 8
python -m me193.sim run --gait artifacts/optimization/best_gait.json --out artifacts/best --duration 15 --video
python -m me193.sim run --ik --out artifacts/ik --video
python -m me193.sim run --pattern pace --out artifacts/pace --video
python -m me193.sim run --environment obstacles --out artifacts/obstacles --video
python -m me193.sim run --environment wind --out artifacts/wind --video
python -m me193.sim run --disabled-motor fl_knee --out artifacts/damaged --video
python -m me193.sim optimize --energy-weight 0.005 --impact-weight 0.001 --out artifacts/multiobjective
```

On this development machine dependencies were installed in `.sim-deps`; PowerShell can use `$env:PYTHONPATH=(Join-Path (Get-Location) '.sim-deps')`. This private dependency folder is not committed. Linux rendering may require a working OpenGL environment; on supported headless systems set `MUJOCO_GL=egl` before running. Without `--video`, physics and plots do not require a display.

## Model and CAD replacement

`models/spec.json` contains dimensions in meters, masses in kg, and a provisional flag. `python -m me193.sim model --spec your-spec.json` regenerates both `robot.xml` and `robot.urdf` from one dimensional specification. The MJCF provides the ground, floating base and torque-limited position actuators used in simulation. The URDF describes identical link geometry, mass/inertia, collisions and joint limits for exchange. MuJoCo trials use MJCF, never PyBullet. Joint limits are hip −1.2…1.2 rad, knee −0.1…2.2 rad, arm −0.7…0.7 rad. Torque limits and all masses require real measurements.

When CAD arrives:

1. Export each rigid moving part separately, with consistent meter units and named joint frames. STEP assembly constraints alone do not reliably define actuator axes, directions or servo zeros.
2. Record measured/estimated mass and center of mass for each rigid assembly (include servo, wiring and pump). Compute inertia about that center, not the CAD origin. Confirm density and unit conversions.
3. Replace primitive visual geometry with decimated meshes. Use simple convex collision geometry; preserve `base`, joint names and matching named position actuators or explicitly update the joint map.
4. Verify joint axes, home pose, calibrated hardware limits and measured servo torque/speed. Keep a floating base and ground only in the simulation scene. Set a new unique `model_id` in model spec, gait files, and robot configuration.
5. Compare URDF and MuJoCo forward kinematics, verify total mass and inertia, inspect contacts at rest, and rerun baseline plus all optimization seeds. Do not reuse a provisional winning gait as hardware approval.
6. Export the resulting data-only gait JSON through the repository release pipeline. Installation must preserve model-ID and joint-limit validation; first hardware trials should be slow, supported, and explicitly armed.

## Measurements and optimization

After a one-second settling interval with fixed starting targets, the gait starts. Forward speed is `(whole_robot_COM_x_end - whole_robot_COM_x_start) / measured_time`; positive x is forward. `subtree_com[base]` includes legs, arm and payload. Report both m/s and cm/s, plus lateral drift, whether the chassis fell below 8 cm, and the precise interval. Centroid trajectories and joint angle, speed, and actuator torque are sampled at 50 Hz; rendering is 30 fps. Integrated absolute mechanical work is a proxy, not electrical battery energy. The peak generalized joint constraint-force norm is an impact proxy, not a directly measured ground force.

Random search samples bounded sinusoid parameters. Hill climbing accepts improved candidates and perturbs its current best. Cross-entropy search updates its Gaussian distribution every six candidates from the top two. Each method uses the same evaluation budget and explicitly recorded seeds. Plots show mean ± one standard deviation of best upright speed across seeds, not confidence intervals. The optimization score also penalizes falling and lateral drift; optional energy and impact weights support multiple objectives. Consequently the selected best score can differ from the fastest raw displacement. Training and longer verification trials are separate; a finite search is not a global-optimality claim.

Planar FK is `x = -L1 sin(q1) - L2 sin(q1+q2)`, `z = -L1 cos(q1) - L2 cos(q1+q2)`. The analytical IK solves a reachable Cartesian foot loop and is available via `--ik`. The portable gait update schema is sinusoidal; IK is a separate simulation planning experiment, not mislabeled as a sinusoidal update.

## Assignment evidence

The `artifacts` directory holds actual run metadata, PNG frames, MP4 videos, CSV traces, learning curves, and portable gait JSON. Use `python -m me193.sim.evidence` to export per-link/joint URDF snippets, highlighted robot images, frame contact sheets, and a rubric evidence index for your own slides. Unperformed public posting, CAD comparisons, student/title details and grace-hour accounting remain explicitly pending. No grade or measured hardware speed is claimed.

Reference: [MuJoCo Python API](https://mujoco.readthedocs.io/en/latest/python.html) and [MuJoCo simulation functions](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html).

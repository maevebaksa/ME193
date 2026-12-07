# ME193 · Robot and gait laboratory

A modular platform for a four-legged robot with two LX16A bus servos per leg, a two-axis arm, and a soft pneumatic gripper. Includes a Raspberry Pi runtime, a Steam Deck mission controller, MuJoCo simulation, and reproducible gait optimization.

**Current status:** native Python controller, Pi runtime, and an actual STEP-derived URDF/MuJoCo model with measured simulation experiments. Estimated model mass is 2.719 kg. Physical actuator calibration, pad friction, and Steam Deck gamepad behavior still require commissioning. The robot starts disarmed. No command received over Wi-Fi executes arbitrary code.

The final-CAD workspace is documented in [CAD model](docs/cad-model.md), [component mass sources](docs/component-mass-sources.md), [doggy paddle](docs/doggy-paddle.md), and [assignment evidence](docs/cad-assignment-evidence.md). The paddle drives only the front legs; rear joints hold a support pose. Gaits remain simulation candidates until hardware commissioning.

**Best tested qualifying gait:** 0.01951 m/s (**1.951 cm/s**) centroid speed in a 60-second simulation, with no falls or active joint-stop constraints. See the [final report](artifacts/cad_cartesian_refinement/FINAL_REPORT.md), [annotated movie](artifacts/cad_cartesian_refinement/finalist_30s/gait.mp4), and [friction sensitivity](artifacts/cad_robustness_finalist_098/summary.json). Nominal front/rear friction is 0.8/0.1; these are estimates. The pads must cover the contact edges, as confirmed for this build.

To try the final robot profile without hardware, double-click `scripts/launch-cad-controller.cmd`, or run:

```sh
python -m me193.controller --demo --config configs/robot-cad.json --gaits gaits/cad --state-dir .local-cad-demo
```

Add `--setup` to practice motor identification and logical ID rewriting. This demo uses separate calibration files from the earlier provisional robot.

The default is **Doggy paddle (fast)**; **Doggy paddle (lower drift)** is the slightly slower neighboring variant. Startup/Home moves into the selected default support pose over three seconds. Older failed/curved experiments are archived under `gaits/cad/experimental` and excluded from the normal Drive menu and release bundle. An already-open controller must be relaunched to load a changed configuration; practice motor assignments remain in its separate state directory.

## Start here

Python 3.10+ is required (tested with Python 3.12). Open a terminal at the project root:

```sh
python -m venv .venv
# Linux / Steam Deck / Pi:
source .venv/bin/activate
# Windows PowerShell instead:
# .venv\Scripts\Activate.ps1
python -m pip install -e '.[controller,sim,dev]'
```

For the native controller alone, use `python -m pip install -e '.[controller]'`. On the Pi use `python -m pip install -e '.[robot]'`.

Launch the **native Python desktop app** with its own simulated robot:

```sh
python -m me193.controller --demo
```

For motor discovery, identification, and actual simulated bus-ID rewriting:

```sh
python -m me193.controller --demo --setup
```

Both launch a real Qt window, with no browser or HTTP server. The **System** page can switch the local demo between Drive and motor setup. The robot is dry-run only; closing the app stops its owned simulator. Practice calibration is stored separately in the app's state directory. Drive preview uses the original provisional configuration so narrowed practice limits cannot break it.

For a real Pi, start `python -m me193.robot --hardware --config configs/robot.local.json` on the Pi with `ME193_TOKEN` set. Open `python -m me193.controller` on the Deck/PC and enter its address, port, and matching token in System. The app uses direct acknowledged UDP. Physical motors require completed calibration. Use `--fullscreen` on the Deck.

The earlier browser controller remains available only through `python -m me193.controller --web`; it is no longer the default.

## What is included

| Component | Features | Guide |
|---|---|---|
| Pi runtime | LX16A adapter, GPIO 17/27, pneumatic pulses, scripts, watchdog, E-stop, ME134 BLE parsing | [Hardware and commissioning](docs/hardware.md) |
| Native Steam Deck UI | Paths, gamepad/touch movement and arm, Drive pump/valve, diagnostics, servo ID programming | [Native controller](docs/native-controller.md) |
| MuJoCo | URDF/MJCF generation, mass/inertia/contact/limits, FK/IK, footage and telemetry | [Simulation and optimization](docs/simulation.md) |
| Optimization | Random search, hill climber, cross-entropy, repeated seeds, learning curves, data-only gait export | [Simulation and optimization](docs/simulation.md) |
| Distribution | GitHub gait releases, checksum/model validation, Deck download and UDP upload, idle software updates | [Updates and recovery](docs/updates.md) |
| CAD handoff | Empty `cad/` directory, component/axis/mass requirements, replacement workflow | [CAD handoff](docs/cad-handoff.md) |
| Verification | Independent system compatibility tests and limitations | [Validation](docs/validation.md) |

The native UI reuses the exact colors, stylesheet, card/button geometry, touch controls, and inline panels from [your ME134 Qt app](https://github.com/maevebaksa/ME134-Code/blob/main/tools/deck_native.py). ME193-specific controls replace fish-specific functions; pump/valve controls are directly on Drive. Existing `lx16a.py` and `servo-control.py` are preserved; the latter is a legacy Windows-only script, not the new runtime entry point.

## Physical setup

Copy `configs/robot.json` to `configs/robot.local.json`. Set the serial port. Start `python -m me193.robot --hardware --setup --config configs/robot.local.json`, then use the System motor wizard to scan IDs, identify one motor with a small nudge, and assign all FL/FR/BL/BR hips/knees and two arm axes. Use **Program servo ID** to write the suggested logical bus ID, then save the assignment. Target-ID conflicts are rejected and the write is verified. Measure limits, direction, and neutral positions. Completing the wizard saves calibration; restart without `--setup` for operation. Read the hardware guide before enabling physical outputs.

GPIO 17 is pump control; GPIO 27 is valve control. The Pi uses **3.3 V GPIO**, so the 5 V active-low board needs a compatible level-shifting interface. The default pneumatic sequence assumes pump-on inflates and valve-on vents; verify your board and plumbing. A configurable pulse timeout bounds both outputs. Emergency stop disables torque, so support the mechanism during setup.

Internal joint names `rl`/`rr` correspond to BL/BR. The extra motors are two arm axes; gripper inflation uses the pneumatic board. Movement counts are **gait cycles**, not measured centimetres or turn degrees.

## Simulation and evidence

```sh
python -m me193.sim model
python -m me193.sim run --duration 8 --video
python -m me193.sim optimize --iterations 100 --seeds 0 1 2
python -m me193.sim run --gait artifacts/optimization/best_gait.json --out artifacts/best --duration 15 --video
python -m me193.sim.evidence
```

The final robot's evidence is under `artifacts/cad_*`: CAD renders, full URDF and highlighted parts, videos, centroid and motor traces, seeded searches, and long-run heading checks. Start with [CAD assignment evidence](docs/cad-assignment-evidence.md) and the [suggested slide plan](docs/assignment-slide-plan.md). A positive short trial is not sufficient: final forward candidates must maintain positive centroid/body progress, remain upright, and satisfy heading/lateral limits in longer runs.

The older files directly under `artifacts/` describe a **different provisional model**. Its approximately 25 cm/s result is historical demonstration evidence, not the final CAD robot's performance. Keep those results separate from the CAD assignment figures and hardware gait selection.

You prepare the assignment decks. No discussion-board or portfolio posting has been performed. Add your CAD to `cad/` when ready; the placeholder robot must then be replaced and optimization rerun.

## Development

```sh
python -m pytest -q
python -m compileall -q me193
python -m me193.updates gaits/demo-trot.json --output dist
```

The tests include actual localhost UDP/HTTP traffic and require loopback networking. CI runs the test suite on GitHub. See `docs/validation.md` for the verified integration boundaries. Keep tokens and local calibration out of commits.

# ME193 · Robot and gait laboratory

A modular platform for a four-legged robot with two LX16A bus servos per leg, a two-axis arm, and a soft pneumatic gripper. Includes a Raspberry Pi runtime, a Steam Deck mission controller, MuJoCo simulation, and reproducible gait optimization.

**Current status:** runnable dry-run software and a measured provisional simulation. Physical hardware, final geometry, actuator calibration, and Steam Deck gamepad behavior still require commissioning. The robot starts disarmed. No command received over Wi-Fi executes arbitrary code.

## Start here

Python 3.10+ is required (tested with Python 3.12). Open a terminal at the project root:

```sh
python -m venv .venv
# Linux / Steam Deck / Pi:
source .venv/bin/activate
# Windows PowerShell instead:
# .venv\Scripts\Activate.ps1
python -m pip install -e '.[sim,dev]'
```

For the controller alone, `python -m pip install -e .` is enough. On the Pi use `python -m pip install -e '.[robot]'`.

Run a safe local demo in two terminals, setting the **same** private token in each:

```sh
export ME193_TOKEN='choose-your-own-long-random-token'
python -m me193.robot --bind 127.0.0.1
```

```sh
export ME193_TOKEN='choose-your-own-long-random-token'
python -m me193.controller
```

PowerShell uses `$env:ME193_TOKEN='choose-your-own-long-random-token'` instead of `export`. Open **http://127.0.0.1:8080**, enter the token in **System**, and connect. The demo never opens serial or GPIO. Select a gait while disarmed, arm, then use Drive or run a path. E-STOP stays visible on every tab.

## What is included

| Component | Features | Guide |
|---|---|---|
| Pi runtime | LX16A adapter, GPIO 17/27, pneumatic pulses, scripts, watchdog, E-stop, ME134 BLE parsing | [Hardware and commissioning](docs/hardware.md) |
| Steam Deck UI | Paths, gamepad/touch movement and arm, gripper, lifecycle, diagnostics, motor mapping, beacon layout | [Controller](docs/controller.md) |
| MuJoCo | URDF/MJCF generation, mass/inertia/contact/limits, FK/IK, footage and telemetry | [Simulation and optimization](docs/simulation.md) |
| Optimization | Random search, hill climber, cross-entropy, repeated seeds, learning curves, data-only gait export | [Simulation and optimization](docs/simulation.md) |
| Distribution | GitHub gait releases, checksum/model validation, Deck download and UDP upload, idle software updates | [Updates and recovery](docs/updates.md) |
| CAD handoff | Empty `cad/` directory, component/axis/mass requirements, replacement workflow | [CAD handoff](docs/cad-handoff.md) |
| Verification | Independent system compatibility tests and limitations | [Validation](docs/validation.md) |

The UI follows the dark teal/mint style of [your ME134 controller](https://github.com/maevebaksa/ME134-Code/blob/main/tools/deck.html). Existing `lx16a.py` and `servo-control.py` are preserved; the latter is a legacy Windows-only script, not the new runtime entry point.

## Physical setup

Copy `configs/robot.json` to `configs/robot.local.json`. Set the serial port. Start `python -m me193.robot --hardware --setup --config configs/robot.local.json`, then use the System motor wizard to scan IDs, identify one motor with a small nudge, and assign all FL/FR/BL/BR hips/knees and two arm axes. Measure limits, direction, and neutral positions. Completing the wizard saves calibration; restart without `--setup` for operation. Read the hardware guide before enabling physical outputs.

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

`artifacts/` contains actual sample runs, videos, frames, centroid traces, motor plots, optimization history, and material for your assignment slides. In the final matched 14-second measurement windows, the hand-coded baseline measured **0.2105 m/s** and the selected optimized gait measured **25.08 cm/s**, a **19.1%** improvement. The optimized run remained upright with about **2.7 cm** lateral drift. See [results and limitations](artifacts/RESULTS.md), [the recommended video](artifacts/best_long/gait.mp4), and [slide-ready assets](artifacts/slide_assets). These are provisional-model measurements, not final hardware performance or a global maximum.

You prepare the assignment decks. No discussion-board or portfolio posting has been performed. Add your CAD to `cad/` when ready; the placeholder robot must then be replaced and optimization rerun.

## Development

```sh
python -m pytest -q
python -m compileall -q me193
python -m me193.updates gaits/demo-trot.json --output dist
```

The tests include actual localhost UDP/HTTP traffic and require loopback networking. CI runs the test suite on GitHub. See `docs/validation.md` for the verified integration boundaries. Keep tokens and local calibration out of commits.

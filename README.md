# ME193 · Robot and gait laboratory

**Steam Deck installer:** [install ME193 Robot and add it to Gaming Mode](docs/steam-deck-install.md). Installs inside your home folder and provides a native launcher for the preserved older gait library.

**Pi boot installation:** [one-script installer and service controls](docs/pi-boot-install.md). Starts the real robot in normal, disarmed command mode at boot, with the preserved older CAD-clearance gaits available. No SSH session or setup wizard is required after installation.

**Servo alignment:** use **System → Servo center trim** to correct each motor's 120° midpoint in software. See the [trim guide](docs/servo-center-trim.md). Saving while disarmed does not move a motor.

**Separate 6 V tracking/reserve update:** [study and assumptions](docs/timed-command-study.md), [Milestone 9 appendix](Milestone%209/timed_command_6v/START_HERE.md), [Milestone 10 appendix](Milestone%2010/timed_command_6v/START_HERE.md), and [Steam Deck experimental import](docs/timed-gait-deck-import.md). The original controller, gait library and speed-only results below remain intact. New timed-reference candidates use stricter torque-reserve/tracking screening; the old fast results do not establish compliance with those constraints.

**Model correction:** exact solid checks found upper/lower leg interference in the v3 gait paths, including the previously published 4.679 cm/s crawl. Those speeds remain historical simulations. V4 added CAD-derived knee restrictions and four passive, bracket-limited feet; v5 retains that geometry and revises mass/COM/inertias. See [geometry corrections](docs/clearance-model-v4.md) and [mass audit](docs/mass-audit-2026-12-08.md).


A modular platform for a four-legged robot with two LX16A bus servos per leg, a two-axis arm, and a soft pneumatic gripper. Includes a Raspberry Pi runtime, a Steam Deck mission controller, MuJoCo simulation, and reproducible gait optimization.

**Current status:** native Python controller, Pi runtime, and an actual STEP-derived URDF/MuJoCo model with measured simulation experiments. Revised nominal mass is **2.534 kg**, including an approximately 350 g canopy anchor; uncertain hardware and manufacturing details are tested separately. Physical actuator calibration, pad friction, and Steam Deck gamepad behavior still require commissioning. The robot starts disarmed. No command received over Wi-Fi executes arbitrary code.

The current simulation model is **me193-cad-mass-v5**, with four passive feet constrained by CAD-derived bracket stops, eight leg motors and two arm motors. The controller's existing v4 calibration/gait configuration is retained; simulation results do not silently replace hardware commands. See [passive feet](docs/bracket-feet-model.md), [CAD model](docs/cad-model.md), and [component mass sources](docs/component-mass-sources.md). Earlier rigid-foot, unrestricted-hinge and knee-unconstrained models are superseded. Hardware startup rejects those known old CAD profiles; their historical dry-run results remain reproducible.

For PowerPoint ingredients, open **[Milestone 9](Milestone%209/START_HERE.md)** and **[Milestone 10](Milestone%2010/START_HERE.md)**. Each contains current-model evidence, captions, speed calculations, full URDF and a rubric guide. Old evidence is explicitly quarantined under `historical_rigid_feet` and `historical_inverted_feet`. You prepare the decks and supply personal details, physical photos and posting links.

**Revised-mass evidence:** the new milestone appendix uses `models/cad_mass_v5` and `artifacts/cad_turn_v2`. It includes 192 independently audited turning-optimizer calls, full-minute comparisons, contact/mass/control sensitivity, support diagnostics and refreshed videos. Unchanged forward commands measure 24.582 cm/s (fast) and 22.767 cm/s (straighter) on v5. Read [release notes](docs/release-0.7.0.md) and [study protocol](docs/turning-v2-study.md). No physical tipping guarantee follows from a no-fall simulation.

The following earlier four-leg and turning results use **v4's 2.719 kg mass estimate**. Experiments are under `artifacts/cad_lift_search/cad_filtered_optimizer`; [the gait guide](docs/four-leg-gaits.md) describes their assumptions. Grippy rear pads and slippery rear pads are separate physical configurations; selecting a gait cannot change the pads.

**Optimization evidence:** random search, hill climbing and CEM each completed 24 physics evaluations with three seeds: **216 formal evaluations**, plus 25 separately counted screening trials. The [study notes](artifacts/cad_lift_search/cad_filtered_optimizer/STUDY_NOTES.md) explain the common warm start, predeclared budget extension and qualification criteria. The [independent audit](docs/optimization-validation.md) reconstructs the random proposals and optimizer updates. Finalists receive separate 30- and 60-second trials and CAD checks. Each foot must actually clear the ground and unload during its swing; planned ankle-pin lift alone does not count. All four pads use assumed friction 0.8, the target slew ceiling is 5 rad/s, and the nominal 6 V torque-speed model remains unchanged.

**Fastest selected simulated gait: 0.24451 m/s = 24.451 cm/s**, measured over the post-settling portion of a 60-second trial. A separate taller-stance trot comparison and twelve-evaluation CEM refinement improved on the formal study's crawl, followed by matched arm-pose trials and two eight-evaluation supplementary hill climbs. See the [movie](artifacts/cad_lift_search/cad_filtered_optimizer/finalist_video/gait.mp4) and [complete result](artifacts/cad_lift_search/cad_filtered_optimizer/FINAL_REPORT.md). This is the fastest qualified candidate tested, not a global optimum or a hardware measurement.

The controller defaults to the **straighter extended-arm trot (22.489 cm/s)**. The faster tucked-arm alternative has more drift: about 9.84 degrees of final heading change and 1.30 m of lateral travel during its long test. Both choices and the slow hand-coded baseline are available. Select while disarmed, then explicitly use Home/Startup to apply that gait's initial leg and arm pose. The feet remain passive and sole-down without flipping; they can tilt during the gait and are not held parallel by hidden actuators.

**Turning is disabled for the two fast choices:** their forward gait is stable in the tested model, but reversing inside-leg motion caused failed turn trials. Twelve separate left/right comparisons identify slow crawl arcs as promising, still uncommissioned candidates. See [turning research](docs/turning-research.md). The controller rejects restricted turn commands and displays the limitation on Drive; no turn-angle calibration is claimed.

**Dedicated turns have now been optimized separately:** 96 random-search/hill-climbing evaluations across two seeds per direction, plus four baselines. The 60-second simulation winners reach about **1.537 degrees/s left** and **1.639 degrees/s right**. A tighter right alternative reaches **1.546 degrees/s** with less translation. Videos, learning curves and the speed-versus-drift comparison are in both milestone folders under `corrected_passive_feet/turning/optimized`. These are research trajectories, not installed controller turn commands. See [turning optimization and reproduction](docs/turning-optimization.md).

The CAD dry-run launcher is `scripts/launch-cad-controller.cmd`. The corrected profile uses `configs/robot-cad-clearance.json` and `gaits/cad-clearance`, with separate practice calibration. No real robot is connected by the demo. Add `--setup` to practice motor identification and ID rewriting. Older CAD profiles and gaits remain historical.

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

For a real CAD robot, start `python -m me193.robot --hardware --config configs/robot.local.json --gaits gaits/cad-clearance` on the Pi with `ME193_TOKEN` set. Open `python -m me193.controller --config configs/robot-cad-clearance.json --gaits gaits/cad-clearance` on the Deck/PC and enter its address, port, and matching token in System. The app uses direct acknowledged UDP. Physical motors require completed calibration. Use `--fullscreen` on the Deck.

The earlier browser controller remains available only through `python -m me193.controller --web`; it is no longer the default.

## What is included

| Component | Features | Guide |
|---|---|---|
| Pi runtime | LX16A adapter, GPIO 14/15, continuous grab and timed manual pulses, scripts, watchdog, E-stop, ME134 BLE parsing | [Hardware and commissioning](docs/hardware.md) |
| Native Steam Deck UI | Paths, gamepad/touch movement and arm, Drive pump/valve, diagnostics, servo ID programming | [Native controller](docs/native-controller.md) |
| MuJoCo | URDF/MJCF generation, mass/inertia/contact/limits, FK/IK, footage and telemetry | [Simulation and optimization](docs/simulation.md) |
| Optimization | Random search, hill climber, cross-entropy, repeated seeds, learning curves, data-only gait export | [Simulation and optimization](docs/simulation.md) |
| Distribution | GitHub gait releases, checksum/model validation, Deck download and UDP upload, idle software updates | [Updates and recovery](docs/updates.md) |
| CAD handoff | Supplied STEP, component/axis/mass requirements, replacement workflow | [CAD handoff](docs/cad-handoff.md) |
| Verification | Independent system compatibility tests and limitations | [Validation](docs/validation.md) |

The native UI reuses the exact colors, stylesheet, card/button geometry, touch controls, and inline panels from [your ME134 Qt app](https://github.com/maevebaksa/ME134-Code/blob/main/tools/deck_native.py). ME193-specific controls replace fish-specific functions; pump/valve controls are directly on Drive. Existing `lx16a.py` and `servo-control.py` are preserved; the latter is a legacy Windows-only script, not the new runtime entry point.

## Physical setup

Copy `configs/robot-cad-clearance.json` to `configs/robot.local.json`, preserving any previous measured calibration separately. Set the serial port. Start `python -m me193.robot --hardware --setup --config configs/robot.local.json --gaits gaits/cad-clearance`, then use the System motor wizard to scan IDs, identify one motor with a small nudge, and assign all FL/FR/BL/BR hips/knees and two arm axes. Use **Program servo ID** to write the suggested logical bus ID, then save the assignment. Target-ID conflicts are rejected and the write is verified. Measure limits, direction, and neutral positions. Completing the wizard saves calibration; restart without `--setup` for operation. Read the hardware guide before enabling physical outputs.

BCM GPIO 14 is pump control; BCM GPIO 15 is valve control. LOW means ON and HIGH means OFF at the Pi. The board is described as active high across its input, with the GPIO sinking the return. This still requires an interface that keeps 5 V off the Pi GPIO; the Pi uses **3.3 V GPIO**. Reserve these pins for pneumatics rather than the header UART. On the Deck, hold X to energize the valve and run the pump. Let go to stop pumping while keeping the valve energized. Press Y to release. Release stops the pump before switching the valve off. Verify that the gripper vents with the valve off. Grab keeps both outputs fully on until Release, either output is switched off, or the robot stops. Only manual pulses time out. Emergency stop disables torque, so support the mechanism during setup.

Internal joint names `rl`/`rr` correspond to BL/BR. The extra motors are two arm axes; gripper inflation uses the pneumatic board. Movement counts are **gait cycles**, not measured centimetres or turn degrees.

## Simulation and evidence

```sh
python -m me193.sim model
python -m me193.sim run --duration 8 --video
python -m me193.sim optimize --iterations 100 --seeds 0 1 2
python -m me193.sim run --gait artifacts/optimization/best_gait.json --out artifacts/best --duration 15 --video
python -m me193.sim.evidence
```

Current assignment evidence is organized in the two Milestone folders above. The corrected source model is `models/cad_clearance/robot.xml` with `robot.urdf` alongside it. Use pin-center IK, because two leg motors cannot control a passive foot's angle. Final candidates require measured foot lift, positive centroid/body progress, no falls, and heading/lateral and joint-limit checks in 30- and 60-second trials.

`models/cad` is the superseded rigid-foot model; `models/cad_passive` is the superseded unrestricted-hinge v2 model. `models/cad_bracket` corrects the feet but omits the knee interference limits added in v4. Files directly under `artifacts/` may represent the original provisional robot. Keep all model generations separate. No discussion-board or portfolio posting has been performed.

## Development

```sh
python -m pytest -q
python -m compileall -q me193
python -m me193.updates gaits/demo-trot.json --output dist
```

The tests include actual localhost UDP/HTTP traffic and require loopback networking. CI runs the test suite on GitHub. See `docs/validation.md` for the verified integration boundaries. Keep tokens and local calibration out of commits.

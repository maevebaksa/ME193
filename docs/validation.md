# Independent integration validation

Validated December 7, 2026 by a dedicated test agent, separate from implementation. The agent wrote `tests/test_integration.py`, `tests/test_native_controller.py` and `tests/test_native_launcher.py`, reviewed component contracts, and reported production fixes to the implementation agents.

## Result

**Final CAD-bracket v3 verification: 155 tests passed in 27.59 seconds**, headless/offscreen. Published 3 rad/s gait and configuration, release/download/UDP, startup/home, lower-cap rejection, and UI pad/motor mapping pass. Independent corrected-model 30/60-second certification confirms no foot inversion or hidden passive actuation. See [four-leg-validation.md](four-leg-validation.md); previous v1/v2 physics performance claims are historical and superseded.

**Corrected passive-foot final verification: 125 tests passed in 64.13 seconds.** This includes the published v2 gait, configuration startup/home, release/download/UDP roundtrip and offscreen pad-requirement/motor-assignment checks. See [four-leg-validation.md](four-leg-validation.md) for independent 30/60-second physics and final movie certification. Earlier rigid-foot performance certifications are superseded by the mechanical correction.

**Final CAD/publication verification: 102 tests passed in 19.21 seconds.** The final run used offscreen Qt and dummy SDL drivers, including the real stable-gait release/download/UDP roundtrip. CAD physics, independent 60-second gait certification and the decoded final movie are documented in [cad-validation.md](cad-validation.md). The 62-test result below records the earlier pre-CAD milestone.

**62 tests passed** with Python 3.12, MuJoCo 4.1.0 and PySide6 6.12.1 on Windows. This includes 14 native Qt widget/backend tests, two native CLI subprocess tests, 12 independent integration/contract checks, and the existing simulation, runtime, transport and shared-data tests. Local HTTP and UDP tests needed permission to run outside the network sandbox; their initial sandbox timeouts were environmental, not accepted as passing tests.

Reproduce from the repository root after installing the simulation/development dependencies:

```sh
python -m pytest -q
```

Install `.[controller,sim,dev]` to run all tests. The local validation environment used the project `.venv`, `PYTHONPATH=.sim-deps`, `QT_QPA_PLATFORM=offscreen`, and disabled unrelated globally installed pytest plugins. CI installs the declared project dependencies and runs pytest directly. Native tests skip when optional PySide6 dependencies are absent; a skipped native test module is not a full validation run.

## Native Qt controller checks

The native application is tested directly with QtTest offscreen. It does not start or require an HTTP server or browser. Windows offscreen rendering explicitly loads the installed Segoe UI fonts because the offscreen Qt platform does not automatically discover them.

- Pump on/off and valve on/off buttons are visible on the main Drive screen at 1280 × 800; actual clicks emit the correct existing robot commands.
- All four pages remain within the Deck viewport. Motor setup and diagnostics use vertically scrolling inline panels without clipped horizontal content.
- The motor wizard emits scan, identify, ID programming, assignment, and explicit completion commands. Verified ID programming selects the new address. A separate real-UDP test verifies that a motor readdressed above 32 is rediscovered by the default scan.
- The native backend connects directly over UDP and exercises arm, pneumatics, E-stop and shutdown. No browser-side proxy is involved.
- Urgent E-stop cancels queued ordinary commands. Releasing the deadman cannot be swallowed by an in-flight nonzero movement command: the neutral request uses a separate urgent queue identity, bypasses the transport lock, and suppresses stale telemetry.
- Gamepad intent tests verify left-stick movement/turning, right-stick arm positioning, LB deadman release, and A/X grip commands using synthetic controller input.
- Focus loss clears motion input and stops heartbeat transmission. Closing the application disarms the active robot connection.
- Gait selection waits for upload acknowledgement before selection. Demo mode switching disarms before invoking its mode handler and reconnects to the resulting runtime.

Review found and corrected an empty-anchor Beacons painting error and horizontal clipping in the setup panel. The original 41-test suite remains covered; added physical-ID backend tests and native tests bring the current total to 62.

## Native launcher and subprocess cleanup

Two isolated offscreen tests execute the actual CLI `main()` with `--demo` and with `--demo --setup`. Each creates a real owned robot subprocess, waits for authenticated status telemetry, switches to the other mode through the actual restart handler, confirms telemetry and expected gait availability, then exits the Qt application using a timer.

Both tests verify clean application exit and two reaped child processes. They also bind the released robot UDP port and confirm no authenticated status response after shutdown. Windows socket teardown is given a bounded three-second retry; checking only `Popen.poll()` is insufficient to establish endpoint cleanup. A separate elevated process inventory found no robot subprocess using the tests' temporary configurations after completion. No real desktop interaction or browser automation was used for these smoke tests.

## Interfaces exercised

| Boundary | Evidence |
|---|---|
| Controller HTTP → UDP → robot runtime | Real localhost servers: status, arm, startup, manual locomotion and arm input, diagnostic joint movement, E-stop/reset, shutdown |
| Authentication and local UI access | Wrong token rejected; foreign browser Origin rejected before actuation |
| Urgent stop and malformed requests | E-stop bypasses the normal-command transport lock; malformed HTTP commands return structured errors and leave the server responsive |
| Link loss → actuator state | Missing heartbeat disarms the runtime; later heartbeat does not automatically rearm |
| Pneumatic commands | Grab enables pump, bounded pulse turns it off, watchdog/disarm disables outputs |
| Optimizer → release → Deck → robot | Generated optimized gait is bundled, checksum-verified, downloaded, uploaded over UDP, selected, and sampled within robot limits |
| Gait compatibility | Model mismatch rejected; changing gait while armed rejected; robot and simulator produce identical forward joint targets at several times |
| Motor setup | Discovery returns ten mock motors, explicit identify, all ten assignments, persisted calibration, explicit completion, setup mode cannot arm |
| BLE → UI | ME134 FIS bytes decode to beacon ID, RSSI and age fields expected by controller |
| Physics evidence | Exported speed equals centroid displacement divided by measured time; cm/s conversion verified; model remains marked provisional |
| Packaging | Built wheel contains controller HTML, LX16A driver and shared module; controller JavaScript passes Node syntax parsing |

The automated release test substitutes local bytes for GitHub HTTPS downloads. After publication, a separate live check downloaded [v0.1.0](https://github.com/maevebaksa/ME193/releases/tag/v0.1.0) through the actual updater, verified the manifest checksum and model ID, and constructed the robot runtime with both downloaded gaits (`demo-trot` and `optimized-provisional`). That live check passed. GitHub CI also passed for the release source commit.

## Findings corrected during review

- Controller HTML was initially omitted from wheel package data. `index.html` is now included, along with the top-level LX16A driver.
- CI originally ran unittest discovery only, omitting pytest-style simulator tests. It now runs pytest.
- BLE scanner output originally supplied `seen_at` and a nested beacon identifier while the UI expected `age_s` and `id`. Snapshot normalization now supplies both.
- Saved tighter calibration could prevent restarting setup because example gaits were validated before setup. Setup service startup now omits gait loading so calibration can be repaired.
- Controller shutdown referenced its original connection after switching robots. Shutdown now uses the active server client.

## What these checks do not establish

No physical robot, Pi GPIO, serial bus, real BLE radio, Steam Deck gamepad, electrical interface, or soft gripper was connected during these tests. The hardware backend still needs bench commissioning with the robot supported, correct driver wiring, measured joint limits, and a physical motor-power cutoff. Motor identify runs a bounded synchronous nudge, so software E-stop processing has a brief delay during that operation.

Browser visual interaction was not tested because the user stopped computer use. The legacy HTML/JavaScript were reviewed and parsed, and their HTTP endpoints remain exercised as compatibility tests. The primary native application was tested with QtTest, including geometry, synthetic button clicks and focus state. A real Steam Deck gamepad and touchscreen still require on-device mapping and ergonomics checks.

Simulation results are measurements of the provisional geometry and contact model. They do not predict the final physical robot's speed. The final STEP assembly, masses, inertia, calibration and contact properties must replace the provisional values before hardware gait validation. Plot error bands summarize search-seed variability, not physical uncertainty.

# Independent integration validation

Validated December 7, 2026 by a dedicated test agent, separate from implementation. The agent wrote `tests/test_integration.py`, reviewed component contracts, and reported production fixes to the implementation agents.

## Result

**41 tests passed** with Python 3.12 and MuJoCo 4.1.0 on Windows. This includes the pytest simulation tests, unittest runtime/transport tests, and 12 independent integration/contract checks. Local HTTP and UDP tests needed permission to run outside the network sandbox; their initial sandbox timeouts were environmental, not accepted as passing tests.

Reproduce from the repository root after installing the simulation/development dependencies:

```sh
python -m pytest -q
```

The local validation environment used `PYTHONPATH=.sim-deps` and disabled unrelated globally installed pytest plugins. CI installs the declared project dependencies and runs pytest directly.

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

Browser visual interaction was not tested because the user stopped computer use. The HTML/JavaScript were reviewed and parsed, and their HTTP endpoints were exercised. Steam Deck button mapping, touch ergonomics, display layout, and focus behavior need an on-device check.

Simulation results are measurements of the provisional geometry and contact model. They do not predict the final physical robot's speed. The final STEP assembly, masses, inertia, calibration and contact properties must replace the provisional values before hardware gait validation. Plot error bands summarize search-seed variability, not physical uncertainty.

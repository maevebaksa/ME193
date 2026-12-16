# Native ME193 desktop app

![Native Drive screen](images/native-controller.png)

The default controller is a **PySide6 Qt Python app with direct UDP transport**. It does not embed the web UI or start an HTTP server. Its stylesheet and reusable buttons, touch pads, sliders, cards and inline panels come from `tools/deck_native.py` in the ME134 repository, reference SHA `74ff22760a85317929a062eefac92e11515d459b`. It retains the 1280×800 window, root margins, 28 px cards, 22 px buttons, pale-blue `#98cbff` actions and dark `#0f1418` background. ME193 uses Drive, Paths, Dance and System tabs because its functions differ from the fish robot.

## Install and launch

```sh
python -m pip install -e '.[controller]'
python -m me193.controller --demo
python -m me193.controller --demo --setup
```

Run either demo command, not both. `--demo` owns a separate local dry-run robot with a generated pairing token and an automatically chosen UDP port. It connects automatically. `--setup` starts it in assignment mode. The System page can switch demo modes; switching restarts only the app-owned simulator. No serial or GPIO hardware is opened. Drive uses the supplied `--config` template; motor setup keeps its own saved practice calibration. This separation means assigning deliberately narrow test limits cannot invalidate the demonstration gait on return to Drive.

For the final CAD robot, double-click `scripts/launch-cad-controller.cmd` on Windows, or run `python -m me193.controller --demo --config configs/robot-cad-clearance.json --gaits gaits/cad-clearance --state-dir .local-cad-clearance-demo`. Add `--setup` to practice logical ID assignment. It uses a separate state directory from the original provisional demo and earlier CAD models.

For real hardware, run the Pi runtime separately and launch the controller without `--demo`. Enter the Pi hostname/IP, UDP port and shared token in System. `--robot`, `--robot-port`, `--config`, `--gaits`, `--state-dir` and `--fullscreen` are available. If `ME193_TOKEN` is already set, it connects to the configured endpoint at startup. Successful real-robot connections save the address, port, and token in a separate owner-only `pairing.json` in the state directory. Later launches restore the saved endpoint and token and connect automatically (without arming). System also offers Pair over SSH to retrieve the token with the Pi SSH username/password (credentials remembered locally after success), and Forget token to remove the saved pairing. Demo sessions do not replace real pairing credentials.

For the CAD robot, retain `--config configs/robot-cad-clearance.json --gaits gaits/cad-clearance` on the controller command. The Pi uses its separately commissioned private configuration. The Drive default is the straighter extended-arm trot; the speed-priority tuck and slow baseline are alternatives. Home/Startup applies the selected initial arm/leg pose and resets the gait phase when executed. Selecting a gait does not move motors.

On Windows double-click `scripts/launch-controller.cmd` to open the native demo, or use `.venv\Scripts\pythonw.exe -m me193.controller --demo` for a GUI without a console. On the Steam Deck use `bash scripts/launch-controller.sh --fullscreen` and add that launcher as a non-Steam game, with Steam Input configured as a gamepad.

## Main Drive screen

On the fixed-foot outward120 robot, choose a gait while disarmed to select it without moving. Arm and finish Stand before testing. **Tapping a gait while armed immediately runs one forward cycle**, including when you pick the current gait again. Pause holds the current pose. Use L1 and the stick for continuous driving. The selector follows the Pi's active gait. The Pi checks the selected definition against its installed copy. Update both devices if the versions differ.

Walks are 01 Supported crawl, 02 Recovered crawl, 03 Slow crawl, 04 Straight trot, 05 Speed trot, 06 Supported trot, 07 Tall trot and 08 Quick trot. Basic Stand uses the original 200 mm centered stance. Trot Stand holds the selected trot at phase zero for a level four-foot start, including saved trims. With a crawl selected, it uses the 07 stance and leaves the crawl selected. Neither button starts walking. The menu skips stale uploads, passive-foot files and incompatible entries.

The left stick moves and turns; the right stick moves the two arm axes. Hold L1 to enable manual input. Touch pads use the Hold to move button. A activates the focused menu control; hold X to pump, let go to hold, press Y to vent and B emergency-stops. Open **Drive → Pneumatics** for manual pump and valve buttons. Drive shows live output state. X runs the pump at full duty while held. Letting go stops only the pump. The valve stays energized until Y releases it. Holding X again tops up pressure. Y takes priority over X. The touchscreen follows the same sequence. If pressure leaks back through the stopped pump, use a check valve on the pump side of the solenoid. Update both the Pi and Deck for these controls. Either Off button, Disarm, E-stop or a watchdog timeout also ends the grab. Manual On buttons alone use timed pulses. Home and Stand use the hardware standing pose described below for v4. Shutdown and Disarm retain their configured behavior. L1 is the Deck left shoulder button above L2. For straight-only gaits, sideways stick input is ignored while forward/backward and arm control continue.

Releasing the hold input sends a priority zero-motion command. Switching pages or losing focus clears manual input; backgrounding also stops heartbeats. The robot watchdog remains authoritative. Emergency stop cancels queued commands and bypasses normal transport work. Closing the app requests disarm and, in demo mode, terminates its own simulated robot.

## Motor setup and bus IDs

![Motor setup panel](images/native-motor-setup.png)

In demo mode choose System → Switch demo to motor setup. On the Pi, start its runtime with `--hardware --setup`. Open **Assign motors**:

1. Scan: discovers IDs without commanding movement. The default range includes 0–64.
2. Select an ID and Identify: requests a bounded +3° move; demo mode only changes its simulated angle.
3. Select FL/FR/BL/BR hip/knee or arm motor. The app fills the suggested target ID and current calibration fields.
4. **Program servo ID** changes the device's stored bus address. The service checks target occupancy, writes, then verifies the new ID and disappearance of the old ID. The new ID is selected after verification.
5. Save assignment after confirming zero, direction and limits. Repeat all ten motors, confirm calibration and Complete setup.

Canonical IDs are FL 11/12, FR 21/22, BL 31/32, BR 41/42 (hip/knee), and arm 51/52. Programming is an explicit separate action; merely choosing a joint or saving a mapping does not rewrite hardware. Occupied targets require a free temporary ID; duplicate source IDs require physically isolating motors. See [hardware guide](hardware.md).

## Paths, Dance and persistence

Paths support edit/reorder/import/export and local named saves. Counts remain gait cycles, with wait steps in seconds.

For inverted Dance, select **26 Inverted wide D** while disarmed and support the robot upside down. For upright Dance, select an upright gait. Arm in Drive. Open Dance, choose **Dance stance** and wait five seconds for **Ready**. Hold L1 or the on-screen button. Rock the left stick sideways to shimmy or forward and back to bow. Pull the right stick down to kneel or push it up to rise. Combine the sticks to lean while crouching. Center both while holding to return to level. Release to hold the current pose.

Preferences and paths are UTF-8 JSON files under `~/.config/me193` by default. `--state-dir` selects another directory. Demo calibration and logs live there too. Diagnostics explicitly send one configured joint target at a time. Gait downloads use the same checksummed release pipeline as before; downloading does not activate a gait.


**Application updates:** System → Update application performs a verified fast-forward from the official repository, synchronizes controller dependencies in the running virtual environment, and automatically restarts after success. It confirms disarm before installation and blocks motion during the update. Saved local pairing reconnects automatically after restart, without arming. Errors leave the app open for retry. Source edits are never reset or cleaned.


For the physical v4 robot, **Home** and **Stand** now command the same hardware standing reference over five seconds: all hips -25 degrees and all knees +20 degrees relative to their calibrated centers, using each motor's saved direction. Arms return to their calibrated centers. This uses the owner's reported correctly oriented RL leg as an approximate reference, not CAD assembly offsets or a sampled walking phase. It preserves trims and joint limits. Symmetry is in direction-corrected joint offsets; raw servo readings can differ. This is an unverified hardware pose, not proof of balance.


## 07 Tall trot and leg tracking

Start from a completed Stand. The first selection of 07 places the feet one at a time, then runs the selected cycle. At 50% the placement takes about 3.2 seconds. A repeat close to the starting pose skips placement. The stride is shorter than 04 and the cadence is unchanged. The commanded stance depth is 247 mm. The 16 mm lift is measured at the modeled leg endpoint.

During walking on the outward120 Linux Pi, position queries rotate through the eight leg motors. At 50 Hz with no skips, each front motor is sampled about every 120 ms and each rear motor every 240 ms. Reads use available serial bytes only. Late ticks skip queries. Missing replies generate a warning, so do not assume a silent joint is tracking. The monitor does not measure torque, body tilt, contact force or heading.

Open **System → Telemetry → tracking** to compare logical joint angles in degrees. Each sample includes the commanded target, measured position, signed difference, age and error beyond the last three targets. The peak excess is retained until Trot Stand, Basic Stand or disarm. A single short spring-back may occur between samples.

### Watchdog modes

Pause motion and open **System → Watchdog**. The Pi saves the mode across restarts. Stop is the default. The link timeout and B emergency stop operate independently of this setting.

- **Warning** shows the affected joint after three consecutive readings more than 15° outside its recent command range. Walking continues at the requested speed.
- **Stop** pauses walking at that same threshold. Torque remains enabled. Support and disarm the robot if a joint stays loaded or stalled. Check the mechanism before using Stand to clear the fault.
- **Adaptive** halves the selected speed after two consecutive readings over 10° and drops to one quarter after three over 15°. The slowest joint sets the pace for all legs. Each limiting joint must return within 6° for two consecutive readings before its limit clears. The controller then ramps back toward the selected speed. A sustained error over 15° for 1.5 seconds or missing feedback for about 0.9 seconds of walking on a limiting joint triggers the same pause as Stop.

Adaptive scales gait progression, placement and joint rate limits together. The 50 Hz loop, waits and arm controls keep their ordinary timing. The header shows a percentage of the selected speed while adapting. For example, 50% of a 50% speed setting is 25% of nominal speed.

In ten-cycle MuJoCo runs from Stand at 50%, using estimated fixed-tip geometry and contact friction coefficients of 0.8 and 1.2, 07 reached 5.5 and 5.8 degrees peak body tilt. The baseline 04 reached 15.9 and 18.7 degrees with the tracking pause disabled. The new gait traveled 98 and 82 cm forward with 30 and 19 cm of lateral displacement. It remains slower and can still veer. Simulated position feedback triggered a front-left knee pause during 07 entry at 25% and 100% on the higher-friction surface. Start with a supported 50% trial. Real servo timing, floor grip and tracking remain unverified.


## 08 Quick trot

Select 08 while disarmed, arm, run Trot Stand and wait five seconds. Start at 50% with Adaptive enabled. The first tap while armed runs one cycle. The 247 mm stance and 52 mm minimum outward reach match 07. Compared with 07, the nominal cadence increases by 36%, the stroke shortens from 85 to 80 mm and the lift drops from 16 to 14 mm. Both gaits are straight-only.

In 30-second fixed-tip MuJoCo tests starting in Trot Stand at 50% with simulated Adaptive feedback, the results were as follows. Lateral offset is the absolute final displacement perpendicular to the initial heading.

| Gait | Friction | Forward speed (cm/s) | Lateral offset (cm) | Peak tilt (deg) |
| --- | ---: | ---: | ---: | ---: |
| 07 | 0.8 | 5.12 | 3.10 | 5.60 |
| 08 | 0.8 | 8.34 | 12.63 | 3.28 |
| 07 | 1.2 | 3.72 | 12.72 | 6.95 |
| 08 | 1.2 | 6.83 | 13.64 | 5.21 |

08 gained speed with more drift, especially at lower friction. At 100% and friction 1.2, Adaptive reduced the pace to a quarter of the request during part of the trial and 08 was slower than 07. Actual grip, feedback timing and motor torque are unmeasured. The screening script uses the local replacement shank meshes and runs without the feedback watchdog. Candidate 15 was selected after additional Adaptive comparisons.


## 09 Pivot left and 10 Pivot right

Select the direction while disarmed. Arm, use Trot Stand with the robot supported, then wait five seconds. Tap the selected pivot while armed for one cycle. Hold L1 and move the left stick horizontally for continuous turning in either direction. Forward repeats the selected direction and backward reverses it. Release L1 to pause. When switching from another stance, the Pi allows five seconds for foot placement before starting the selected turn. Pause cancels the queued turn while placement finishes.

The pivots share a level 247 mm deep stance and alternate diagonal support with 6 mm of lift. At 50% with Adaptive enabled, 30-second fixed-tip simulations from the planted pivot pose turned 12.5–24.8 degrees left or 10.3–25.1 degrees right. Peak tilt stayed within 2.23 degrees and the modeled center of mass stayed within 5.8 cm of its start. Tests used friction coefficients 0.8 and 1.2. The angles depend on grip, so use visual feedback. Transitioning from a walking pose can cause greater tilt and drift.

## 11 Bank left and 12 Bank right

Use 11 or 12 for a forward arc. Use 09 or 10 for a tighter pivot. Straight 06 remains available. Select while disarmed, arm, then use Trot Stand with support and wait five seconds. Tap the selected gait while armed for one cycle or hold L1 and push forward to repeat. Choose the other gait to change direction. Horizontal steering is disabled for these arcs. Use 50% and Adaptive for initial supported tests.

These turns preserve the original 06 cadence and normalized foot paths. Lift is reduced to 10 mm. The outside pair extends up to 3 mm as diagonal support develops, returning to a level 244 mm stance at phase zero. The bank follows gait phase and cannot sense body roll or contact force.

In four matched six-cycle time windows at 50% with Adaptive, the 3 mm extension reduced peak-to-peak roll by 13-41% compared with the same arcs at zero extension. In separate 30-second fixed-tip simulations from Trot Stand at friction 0.8 and 1.2, heading changed 18.6-23.7 degrees, forward displacement was 19-31 cm and peak tilt stayed below 3.31 degrees. No physical trials yet.

## 13 Banked pivot

Select while disarmed, arm and use Trot Stand. Wait five seconds. Hold L1 and steer horizontally with the left stick. Selecting while armed runs one left cycle after stance setup. Forward turns left and backward turns right. Pause before changing direction.

The opposing diagonal lifts 6 mm while the outside supporting leg extends 2 mm. The planted feet complete about 74% of their 40 mm sweep by peak lift, then slow toward touchdown. Both sides share the same level start. Timing is open loop and follows commanded lift, without a contact sensor.

At 50% over 20 seconds from the planted pose, four fixed-tip MuJoCo trials (left/right at friction 0.8 and 1.2, 50 Hz slew, no watchdog intervention) produced 8.6 to 18.4 degrees of rotation. Final displacement was at most 5.2 cm and peak tilt was below 2.55 degrees. In matching trials 11/12 traveled 14 to 21 cm forward and peaked at 3.31 degrees. Higher grip reduced rotation, especially turning right. Hardware performance is unverified.


## 06 Supported trot

06 stays straight-only. Select while disarmed, arm, use Trot Stand with support and wait five seconds. Start with a single cycle at 50% and Adaptive. Check tracking before repeating. The gait uses phase timing, without measured contact or heading correction.

When FR and RL lift, RR extends down by up to 2 mm. When FL and RR lift, RL does the same. The extension starts 0.13 cycles after scheduled liftoff, follows a smooth squared sine for 0.25 cycles and ends before touchdown. The front legs get no extra extension. The original 06 cadence is unchanged. Stride is 80% and vertical swing is 32% of the original, about 17 mm of lift at a planted depth of 238.72 mm. The original front knee targets exceeded the simulator's limits by about 1.3 degrees.

In 30-second fixed-tip MuJoCo trials at 50% from the planted pose with 50 Hz target slew and no watchdog intervention, peak-to-peak roll was 9.36 degrees on both surfaces. At friction 1.2 the model drifted 3.8 cm over 1.54 m forward. At 0.8 it drifted 31.8 cm over 2.05 m and yawed 15.2 degrees. Peak tracking errors reached 33.4 degrees. With the same geometry and the extension disabled, a 20-second high-grip trial fell, while lower-grip roll changed very little. These comparisons do not establish hardware stability.

## 14 Low roll

08 Quick trot stays unchanged. After updating both devices, select 14 while disarmed. Support the robot, arm, use Trot Stand and wait five seconds. Start with a single cycle at 50% and Adaptive before holding L1 and pushing forward. Selecting a gait while armed runs a cycle. The menu keeps its arrows in place on the last page. If the available list changes while open, reopen the chooser to confirm the new list.

14 keeps the 80 mm nominal travel and cadence of 08. The horizontal path leads the vertical path by 4 of 96 frames (about 55 ms at half speed). The outward travel range moves from 52-132 to 38-118 mm and nominal lift drops from 14 to 13 mm. A smooth alternating depth correction peaks at about 0.87 mm per side and goes to zero at the level start. It follows gait phase without sensing roll or heading.

### Simulation comparison

Each row compares 30 seconds of forward walking from the corresponding planted Trot Stand. The 50 Hz Pi runtime used Adaptive with simulated joint feedback. The model has rigid lower legs with no foot bodies or pin joints. Friction and added tip mass are estimates. Slip is summed over the four rigid contacts carrying at least 1 N and divided by forward distance. It is a simulation metric, not a fraction of steps that slip.

| Friction | Roll range 08 / 14 (deg) | Slip 08 / 14 (m per m) | Speed 08 / 14 (cm/s) | Absolute drift 08 / 14 (cm) |
| --- | --- | --- | --- | --- |
| 0.6 | 5.71 / 4.11 | 0.384 / 0.220 | 7.98 / 9.40 | 12.0 / 1.0 |
| 0.8 | 5.89 / 3.98 | 0.204 / 0.164 | 8.47 / 9.36 | 14.2 / 9.5 |
| 1.0 | 8.67 / 3.50 | 0.426 / 0.145 | 6.25 / 9.40 | 18.0 / 14.1 |
| 1.2 | 9.85 / 3.88 | 0.367 / 0.118 | 6.77 / 9.24 | 18.5 / 8.0 |
| 1.4 | 11.19 / 4.11 | 0.326 / 0.148 | 6.52 / 8.98 | 11.7 / 9.0 |

The 60-second trials at friction 0.8 and 1.2 held the same peak-to-peak roll, but accumulated 35.5 and 29.3 cm of lateral drift. Heading still needs operator correction. Peak contact force was slightly higher than 08 on some surfaces. Simulation assumes ideal feedback transport and healthy motors.

Regenerate 14 with `python -m scripts.optimize_roll build`. The optional `screen` and `compare` commands require MuJoCo and the four local replacement shank meshes under `artifacts/tonight`. Screening uses fixed target slew and short runs. The comparison replays finalists with Adaptive for 30 seconds at each grip setting. Trial 237 had lower worst-case roll than 243, which favored lower slip.

## 15 Split trot and 16 Level trot

Both experimental straight gaits start with four planted rigid leg tips. Select while disarmed, arm, use Trot Stand with support, wait five seconds and start with one cycle at 50% and Adaptive. Neither has been tested on the physical robot. Leave 08 and 14 available as controls.

Both advance horizontal travel six frames at the front and four at the rear relative to vertical motion, with 15% higher cadence than 08 and 14. 15 uses 79 mm travel, 12 mm front lift and 13 mm rear lift. 16 uses 76 mm travel, 11 mm lift and a stronger alternating depth correction.

| Gait | Worst roll range (degrees) | Worst loaded tip slip (m/m) | Slowest forward speed (cm/s) | Worst drift (cm/m) |
| --- | ---: | ---: | ---: | ---: |
| 14 | 4.11 | 0.220 | 8.97 | 5.00 |
| 15 | 3.28 | 0.181 | 10.76 | 3.81 |
| 16 | 2.70 | 0.199 | 9.96 | 4.22 |

These are independent extremes across five 30-second simulations at friction 0.6 through 1.4 with 50% Adaptive. In 60-second runs at 0.8 and 1.2, 15 peaked at 2.77 degrees of roll and 16 at 2.53 degrees. 16 slipped more than 14 on higher grip. Both can accumulate heading error, and 14 drifted less on some surfaces.

The offline search in `scripts/overnight_roll.py` uses the fixed-tip meshes in `artifacts/tonight`. It saves progress to `artifacts/overnight_roll` and never changes the Deck menu itself. Use an ISO timestamp with time zone for `--until`. Create an empty `STOP` file in the output folder to stop after the current batch. Use a fresh output folder if the simulation model or reference gait changes.

## 17 Stride trot

Experimental straight gait for fixed tips. Select 17 while disarmed, support the robot, arm, and use Trot Stand. Wait for the five-second transition to finish. Start with one cycle at 50% with Adaptive enabled. Stop if the legs bind, slip badly or a servo clicks or overheats. Switch back to 08 while disarmed.

The nominal stance increases from 247 to 255 mm. The 76 mm stroke spans 51–127 mm outward with 13 mm nominal lift, a four-frame horizontal lead and a 2 mm alternating depth coefficient. Cadence increases 24% over 08. The speed gains reflect all these changes together.

Run `python -m scripts.screen_height` with the local fixed-tip meshes for a 30-second MuJoCo comparison at 50% with Adaptive. Torque columns report the highest individual motor RMS in each joint group over the walking interval.

| Gait | Friction | Speed (cm/s) | Roll range (deg) | Hip RMS (Nm) | Knee RMS (Nm) | Lateral drift (cm) |
| --- | --- | --- | --- | --- | --- | --- |
| 08 | 0.8 | 8.33 | 5.89 | 0.511 | 0.676 | 12.57 |
| 17 | 0.8 | 10.15 | 4.07 | 0.465 | 0.614 | 13.57 |
| 08 | 1.2 | 6.95 | 10.17 | 0.550 | 0.739 | 16.64 |
| 17 | 1.2 | 10.52 | 4.13 | 0.467 | 0.568 | 11.59 |

Peak knee torque still reached approximately 1.47 Nm on both gaits. The simulation assumes estimated inertia, friction and a 6 V torque-speed curve. Hardware performance and thermal behavior remain unverified.

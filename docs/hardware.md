# Robot hardware and first setup

The installed driver is for LewanSoul LX-16A serial bus **servos**, not stepper motors. Confirm the motor label before wiring. Four legs use eight servos; two additional arm axes carry the pneumatic soft gripper. Keep the existing `lx16a.py` MIT copyright notice. Servo IDs, zero offsets, directions and travel limits are configuration data, not hardcoded in the gait.

## GPIO and pneumatic board

Use BCM GPIO **14** (physical pin **8**) for pump and BCM GPIO **15** (physical pin **10**) for valve. **LOW = ON; HIGH = OFF** at the Pi. The driver retains `active_high=False` and starts/stops both outputs OFF. The board itself is described as active high across its input terminals; pulling its return low creates the activating differential. That does not change the required software polarity.

A direct connection between a 5 V-referenced input and a Pi output is not automatically safe: Pi GPIO is 3.3 V, not 5 V tolerant, and HIGH leaves approximately 1.7 V across a 5 V-to-GPIO input. Without the board's input circuit, neither safe pin voltage/current nor reliable OFF is established. Use a suitable buffer or isolated interface that protects the Pi and preserves LOW-at-Pi = ON. Ensure the interface defaults to OFF during boot/reset and power loss. See [Raspberry Pi electrical specifications](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html).

GPIO 14/15 also serve the header UART. Disable the serial console and any UART function using those pins before connecting the pneumatic controls; use the USB servo-bus adapter rather than that header UART. See [Raspberry Pi UART configuration](https://www.raspberrypi.com/documentation/computers/configuration.html). No Pi boot settings are changed automatically by this repository.

Existing installations keep their local calibration. Update only the `gpio` object in the configuration passed to the Pi service, then restart while disarmed:

```json
"gpio": {"pump": 14, "valve": 15}
```

Use BCM numbers, not header pin numbers. Previously published experiment bundles retain their original configuration snapshots; apply the same GPIO edit to any such bundle before commissioning it on hardware.

Grab and Pump on energize the valve first, then start the pump. Release, Pump off, Valve off and either manual pulse timeout stop the pump before de-energizing the valve. Valve on alone does not start the pump. Plumb the valve so ON connects the pump to the gripper and OFF vents the gripper. Confirm your valve plumbing and board polarity before enabling. Stop turns both outputs OFF; whether this retains or vents pressure depends on the valve. A physical pressure limit and hardware power cutoff remain necessary for testing.

The Deck sends `grip_pump` every 150 ms while X is held. On X-up, `grip_hold` stops the pump and keeps the valve energized. Missing refreshes for 500 ms also stop the pump. Y sends `grip` with `closed=false` to vent. A stopped pump may allow backflow. A check valve between pump and valve can prevent this while keeping the vent path clear.

Scripted grab and legacy `grip` with `closed=true` hold both active-low outputs steadily LOW at 100% duty until Release, either manual Off command, disarm, E-stop or watchdog timeout. Ending a script alone does not release the gripper. Verify continuous-duty ratings for the pump and valve and use a pressure limiter before sustained operation. Manual pump and valve pulses outside Grab are bounded to 3 seconds by default (`pump_max_on_s`, `valve_max_on_s`, configurable 0.05–30 seconds). These limits do not apply during Grab. Hardware scan runs synchronously while disarmed. Identify runs synchronously for about 250 ms; software E-stop cannot interrupt that short move, so use a physical cutoff and maintain clearance.

Power servos from their appropriately rated external supply and connect the bus through the correct LX serial adapter. Never power motors or pump from GPIO. Support the robot off the ground while assigning motors and measuring limits. A software stop disables torque and the robot may sag.

## Starting the Pi before servo power

In normal hardware mode the Pi opens the controller connection with the robot disarmed. The Deck displays **Waiting for BusLinker / servo power** while the Pi checks the configured serial port and all configured servo IDs. If the adapter is absent or a servo does not answer, the Pi closes that port and tries again after two seconds. Check the service log for the port or missing servo ID.

```bash
sudo journalctl -u me193-robot.service -b --no-pager -n 50
```

After **BusLinker ready**, press **Arm** when ready. The Pi reads each joint again before enabling torque. A serial I/O fault during a move stops playback, requests torque off, switches off the pneumatic outputs and starts recovery. A broken serial link can prevent torque-off commands from reaching motors. Support the robot and use the hardware cutoff if necessary. Recovery never resumes motion or clears a latched emergency stop. Setup mode still allows individual servos to be connected for discovery.

## First run and wizard

1. Install project dependencies on the Pi. Set `ME193_TOKEN` to the same secret on the Pi and controller. Copy `configs/robot-cad-clearance.json` to private `configs/robot.local.json` and set the serial port there. Preserve any existing measured calibration separately before preparing a new model profile.
2. Start `python -m me193.robot --hardware --setup --config configs/robot.local.json --gaits gaits/cad-clearance`. This mode cannot arm or play gaits.
3. In the controller setup page, scan. This reads servo IDs without commanding positions. Default IDs 0–64; expand the range up to 253 if needed. Duplicate physical IDs cannot reliably be distinguished; connect only one of the duplicate-ID servos at a time before readdressing it.
4. Select a detected ID and explicitly press Identify. It reads the current angle, moves at most 3 degrees over 200 ms, then disables torque. Ensure clearance even for this small move. Scan never identifies automatically.
5. After identifying which motor moved, use **Readdress** to write its logical ID into the servo's own bus configuration, then assign that detected ID to the matching joint. These are distinct actions: assignment alone only changes the robot configuration. Use the suggested IDs below. Set the measured center, direction and safe minimum/maximum radians relative to center. The software rejects duplicate assignments and servo travel beyond 0–240 degrees.
6. Confirm all ten assignments. Configuration is atomically saved locally with `calibrated=true`. Restart without `--setup`. Setup completion does not arm the robot.
7. Test each axis at small offsets in diagnostics before using a gait. Configure the home pose, pneumatic behavior and startup/shutdown script for the physical assembly. The current model is `models/cad_clearance`; older CAD models omit physical constraints. CAD joint zero is the imported assembly pose, not a verified electrical servo angle. Keep `--config configs/robot.local.json --gaits gaits/cad-clearance` when restarting for normal operation.

`python -m me193.robot` uses a dry-run backend by default and never accesses GPIO or serial hardware. `--setup` also works without `--hardware` for practicing the wizard.

## Logical servo IDs

| Location | Hip / first axis | Knee / second axis |
|---|---:|---:|
| Front left | 11 | 12 |
| Front right | 21 | 22 |
| Back left (`rl`) | 31 | 32 |
| Back right (`rr`) | 41 | 42 |
| Gripper-carrying arm | 51 | 52 |

Readdressing requires setup mode, disarmed motors, a cleared E-stop and a scanned source ID. The service probes the **actual target ID**, even if it was outside the scan range, before writing. An occupied target is rejected. After writing, the new ID must respond and the old ID must be absent before the operation is reported as verified. Matching configuration references are then saved atomically and calibration is marked incomplete. If verification or saving fails after a write, the UI reports an uncertain outcome and clears discovery: rescan, identify and reassign before continuing. The physical bus write and disk save cannot form a single atomic hardware transaction.

To swap two occupied IDs, first move one motor to an unused temporary ID (for example 200 **only after verifying it is unused**), move the other to the vacated target, then move the temporary ID to its final target. Expand the scan range to include the temporary ID if you rescan. Never assume two servos sharing one ID can be distinguished: identical replies can appear valid. Isolate one motor physically, give it a unique ID, reconnect and rescan. Keep the bus powered reliably during ID writes. No ID is rewritten automatically during scanning or identification.

Dry-run discovery models an independent virtual servo bus, including persistent-in-process ID changes and identification angles. Optional `dry_run_servos` maps IDs to initial angle degrees for practicing a different bus layout; changes to logical joint assignments do not invent or remove simulated motors. Restarting the dry-run service rebuilds its virtual bus from that setting or configured IDs.

## Network and safety behavior

UDP port 19300 accepts versioned JSON commands authenticated by a shared token. Use your trusted Wi-Fi network: the token authenticates but does not encrypt packets. Each request has a unique string `id` and increasing integer `seq`; retries reuse both. Duplicate requests return cached acknowledgements rather than repeating motion. The controller is identified by source IP so its requests can use different UDP ports. One controller owns an armed session; any authenticated controller may emergency-stop. A heartbeat at least every 0.75 seconds is required while armed. A missing heartbeat disables torque, cancels scripts and turns outputs off. Recovery requires explicit rearm. E-stop remains latched until reset, followed by explicit arm.

Movement paths use **gait cycles**, not centimeters: `forward 10` means ten cycles of the chosen gait. Real distance needs measured calibration or feedback. Wait steps use seconds. Homing is a configured pose, not a sensor-seeking procedure. Full servo diagnostics use radians relative to the configured zero and respect limits. Gait uploads are JSON data only and require the robot to be disarmed. Model IDs and joint limits are validated before saving.

Dance uses the outward120 leg joints only. The five-second upright stance targets 200 mm below each hip before foot trims. Inverted Dance requires gait 26 and starts at its trimmed phase-zero stance. Extension is limited to 4 mm beyond this stance, with additional lowering during leans to keep all feet in reach. Height changes by up to 20 mm and combined lean adds up to 14 mm per corner. The runtime limits subsequent movement to 1.2 rad/s per joint. A neutral manual command stops interpolation immediately. Dance targets expire after 300 ms without fresh stick commands, even when heartbeats continue.

## Protocol commands

If the Deck reconnects with an earlier clock or inherits a previous controller's IP address, an authenticated stale request receives the Pi's last sequence number in `last_seq`. The Deck advances its counter and can issue one fresh status, heartbeat, zero-input stop, disarm or emergency stop request. A rejected Arm, movement, setup or calibration command requires fresh input. Rejected packets never refresh the watchdog. Both the Pi and controller need this update. If stale errors persist, close any second controller using the same address.

Request: `{"version":1,"id":"unique","seq":1,"type":"status","payload":{},"token":"shared-secret"}`. Responses echo ID and contain `ok`, optional `error`, and `telemetry`.

Supported types: `status`, `heartbeat`, `arm`, `disarm`, `estop`, `reset_estop`; `manual` (`forward`, `turn`, `arm_x`, `arm_y`, all -1..1); `servo` (`joint`, `position_rad`); `grip` (`closed`), `grip_pump`, `grip_hold`; `pump` / `valve` (`enabled`); `script` (`steps`); `home`, `startup`, `shutdown`; `gait_upload` (`gait`), `gait_select` (`id`); `dance_stand`, `dance` (`sway`, `bow`, `height`, all -1..1). Wizard types: `setup_scan` (`max_id`, default 64), `setup_identify` (`id`, optional `delta_deg`), `setup_readdress` (`id`, `new_id`), `setup_assign` (`joint`, `id`, `zero_deg`, `direction`, `min_rad`, `max_rad`), `setup_complete` (`confirmed`: true). Setup telemetry includes `logical_ids`, `last_identify` and `last_readdress`; successful readdress reports `status: "verified"` with old/new IDs and angle.

# Robot hardware and first setup

The installed driver is for LewanSoul LX-16A serial bus **servos**, not stepper motors. Confirm the motor label before wiring. Four legs use eight servos; two additional arm axes carry the pneumatic soft gripper. Keep the existing `lx16a.py` MIT copyright notice. Servo IDs, zero offsets, directions and travel limits are configuration data, not hardcoded in the gait.

## GPIO and pneumatic board

Use BCM GPIO **17** (physical pin 11) for pump and BCM GPIO **27** (physical pin 13) for valve. Both outputs are active LOW: low activates, high deactivates. The software starts and stops them OFF. A Pi produces **3.3 V logic and is not 5 V tolerant**; active LOW does not make 5 V safe. Use a suitable non-inverting 3.3-to-5 V level shifter or isolated interface rated for your board. Provide external bias that keeps both board inputs HIGH/OFF during boot, reset, power loss and before GPIO initialization. Share ground only as required by the selected interface. Verify board OFF state with the pump supply disconnected before attaching pneumatics.

The example pneumatic mapping assumes valve ON vents and valve OFF closes the vent. Grab closes the valve then powers the pump; release turns off the pump and opens the valve. Confirm your valve plumbing and board polarity before enabling. Stop turns both outputs OFF; whether this retains or vents pressure depends on the valve. A physical pressure limit and hardware power cutoff remain necessary for testing.

Pump and valve activations are bounded to 3 seconds by default (`pump_max_on_s`, `valve_max_on_s`, configurable 0.05–30 seconds). This is a maximum energization time, not pressure regulation; tune it to the gripper hardware and use a pressure limit. Hardware scan runs synchronously while disarmed. Identify runs synchronously for about 250 ms; software E-stop cannot interrupt that short move, so use a physical cutoff and maintain clearance.

Power servos from their appropriately rated external supply and connect the bus through the correct LX serial adapter. Never power motors or pump from GPIO. Support the robot off the ground while assigning motors and measuring limits. A software stop disables torque and the robot may sag.

## First run and wizard

1. Install project dependencies on the Pi. Set `ME193_TOKEN` to the same secret on the Pi and controller. Set the serial port in `configs/robot.json`.
2. Start `python -m me193.robot --hardware --setup`. This mode cannot arm or play gaits.
3. In the controller setup page, scan. This reads servo IDs without commanding positions. Default IDs 1–32; expand the range if needed. Duplicate physical IDs cannot reliably be distinguished; assign unique IDs using the manufacturer's utility first.
4. Select a detected ID and explicitly press Identify. It reads the current angle, moves at most 3 degrees over 200 ms, then disables torque. Ensure clearance even for this small move. Scan never identifies automatically.
5. Assign each motor to front-left/front-right/back-left/back-right hip/knee or an arm axis. Set the measured center, direction and safe minimum/maximum radians relative to center. The software rejects duplicate assignments and servo travel beyond 0–240 degrees.
6. Confirm all ten assignments. Configuration is atomically saved locally with `calibrated=true`. Restart without `--setup`. Setup completion does not arm the robot.
7. Test each axis at small offsets in diagnostics before using a gait. Configure the home pose, pneumatic behavior and startup/shutdown script for the physical assembly. Example geometry and gait amplitudes are provisional until CAD and calibration are supplied.

`python -m me193.robot` uses a dry-run backend by default and never accesses GPIO or serial hardware. `--setup` also works without `--hardware` for practicing the wizard.

## Network and safety behavior

UDP port 19300 accepts versioned JSON commands authenticated by a shared token. Use your trusted Wi-Fi network: the token authenticates but does not encrypt packets. Each request has a unique string `id` and increasing integer `seq`; retries reuse both. Duplicate requests return cached acknowledgements rather than repeating motion. The controller is identified by source IP so its requests can use different UDP ports. One controller owns an armed session; any authenticated controller may emergency-stop. A heartbeat at least every 0.75 seconds is required while armed. A missing heartbeat disables torque, cancels scripts and turns outputs off. Recovery requires explicit rearm. E-stop remains latched until reset, followed by explicit arm.

Movement paths use **gait cycles**, not centimeters: `forward 10` means ten cycles of the chosen gait. Real distance needs measured calibration or feedback. Wait steps use seconds. Homing is a configured pose, not a sensor-seeking procedure. Full servo diagnostics use radians relative to the configured zero and respect limits. Gait uploads are JSON data only and require the robot to be disarmed. Model IDs and joint limits are validated before saving.

Passive BLE supports standard Apple iBeacon advertisements and the ME134 manufacturer format: company `0xffff`, payload `FIS`, version byte `1`, beacon ID `1..16`. Devices include RSSI, timestamp and decoded identifier in telemetry. Scanning requires the optional `bleak` package and a supported Bluetooth adapter. The scanner does not claim RSSI is a precise distance or navigate autonomously.

## Protocol commands

Request: `{"version":1,"id":"unique","seq":1,"type":"status","payload":{},"token":"shared-secret"}`. Responses echo ID and contain `ok`, optional `error`, and `telemetry`.

Supported types: `status`, `heartbeat`, `arm`, `disarm`, `estop`, `reset_estop`; `manual` (`forward`, `turn`, `arm_x`, `arm_y`, all -1..1); `servo` (`joint`, `position_rad`); `grip` (`closed`); `pump` / `valve` (`enabled`); `script` (`steps`); `home`, `startup`, `shutdown`; `gait_upload` (`gait`), `gait_select` (`id`); `ble_mode` (`mode`: `off` or `scan`). Wizard types: `setup_scan` (`max_id`), `setup_identify` (`id`, optional `delta_deg`), `setup_assign` (`joint`, `id`, `zero_deg`, `direction`, `min_rad`, `max_rad`), `setup_complete` (`confirmed`: true).

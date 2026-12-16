# Inverted walking with the LSM6DSOX

Use the forward120 fixed-tip profile on both the Pi and Deck. This experiment assumes no canopy. Keep normal tracking, electrical travel and Trot Stand checks enabled. The IMU is optional. There is no automatic flip, fall arrest or yaw control.

## Set up from the Steam Deck

For the inverted LSM6DSOX with +X toward the arm and +Z pointing down, support the robot, switch off motor power and keep the chassis level. With the Pi paired, open **Drive → IMU → Set up inverted IMU on Pi**. Check the account and press **Configure IMU**. The Deck uses SSH to enable I2C, grant the service user I2C access if needed, save [1, -2, -3] and restart the robot service. Update the Deck and Pi first. Setup then runs offline using the Pi's Linux I2C driver. Existing joint calibration and foot trims stay unchanged. This action leaves correction off even if it was enabled before.

After reconnection, open IMU again. Wait for Ready, check that roll increases when you lift the left side and pitch increases when you lower the arm end. Choose Low only after verifying both directions. If the axes differ, use the manual procedure below.

## Recalibrate and stop

Release the drive controls and let the feet settle. Open **Drive → IMU → Recalibrate** and leave the robot still until Ready returns. This repeats gyro bias measurement without changing the mounted axes, selected strength, or foot trims. Gravity remains the level reference. If the device is offline, reconnect it and restart the service first.

With correction enabled, returning to neutral after inverted driving removes the last height correction and lowers lifted feet to the selected gait's stance depth with individual foot trims. Horizontal targets and gait phase stay fixed. The Pi uses a limited joint rate and stops adjusting once the feet settle. Disarm, a tracking fault or a new pose takes priority.

## Manual sensor check

With motor power off, enable I2C on the Pi. The diagnostic configures the IMU and reads samples through /dev/i2c-1. INT is unused.

```bash
cd ~/ME193
sudo raspi-config nonint do_i2c 0
.venv/bin/python -m me193.robot.imu 1 -2 -3
```

The example assumes the board's X points forward, Y points right and Z points down **when the robot is inverted**. The three arguments select which signed sensor axes point forward, left and up in the walking orientation. For X forward, Y left, Z up use 1 2 3. Both accelerometer and gyro use the same right-handed mapping. The driver probes 0x6A then 0x6B.

Rest the inverted chassis motionless for 60 samples (about 0.6 seconds). The Pi estimates only gyro bias and keeps the actual gravity reference. Roll and pitch must each be within about 20 degrees. The IMU panel reports progress, tilt, a reversed Z axis, acceleration, gyro motion or vibration. Calibration retries automatically. Once ready, lift the left side to check for positive roll, then lower the nose to check for positive pitch. Check both signs and verify it returns near zero. Stop the diagnostic with Ctrl+C. If the device is offline, check the I2C bus, user permissions and chip marking. A LIS3MDL alone cannot provide tilt.

## First walk

To enable measurements, merge these two fields into the existing configs/robot.local.json on the Pi, substituting the verified axes. Preserve all calibration fields. Restart me193-robot.service while supported and disarmed. Keep the chassis still for calibration. The service reports imu.state, roll_deg and pitch_deg in UDP telemetry.

```json
{"imu_axes": [1, -2, -3], "imu_level": false}
```

Start with 21 Inverted D. Support the inverted chassis, select the gait, use Trot Stand and check all tips and wiring before applying forward input. Begin at 50% with short runs on a level surface. Repeat for 22 Inverted fast D. Stop for toe dragging, binding, unexpected lean or a tracking fault. At 50% gait 22 takes 1.2 s per cycle. The table below uses 100%.

After verifying the axes, release L1 and open **Drive → IMU**. The panel shows live roll, pitch and sensor status. Select Off for monitoring only, Low for half gain (1 mm maximum), Normal for the original gain (2 mm), or Strong for 1.5 times gain (3 mm). The Pi saves the selection without a restart. The sensor must be ready to enable correction. An exclamation mark indicates that measurements are unavailable. Correction applies during inverted movement, including pivots, before normal slew limiting. A missing or stale sample (over 80 ms) restores open-loop targets. The filter uses a 0.5 s time constant and rejects accelerometer corrections during large specific-force changes. It cannot separate all translational acceleration from gravity. Set imu_level back to false for monitoring only.

## MuJoCo comparison

Eight cycles per run, 50 Hz controller replay, adaptive leg tracking, no canopy, fixed tips. Each entry gives forward cm/s, peak tilt in degrees and signed lateral drift in cm. The simulated IMU uses ideal 100 Hz base motion without bus delay or measurement noise.

| Floor friction | 21 open loop | 22 open loop | 22 with feedback |
|---|---|---|---|
| 0.35 | 8.94 / 3.05 / -3.48 | 9.20 / 2.22 / -6.11 | 9.00 / 2.17 / -5.45 |
| 0.60 | 8.88 / 3.24 / +1.33 | 11.51 / 2.22 / +1.63 | 11.48 / 2.34 / +0.56 |
| 0.90 | 7.53 / 4.06 / -1.71 | 11.78 / 1.93 / -0.27 | 11.25 / 3.01 / -0.30 |

Gait 22 keeps the 285 mm depth, 50 mm stroke and 54% stance fraction. The 8 mm lift trades 2 mm of clearance for a quicker return. At friction 0.60 the fraction of steps with a modeled actuator at its torque limit rose from 15.6% to 17.3%. The first-cycle plate audit found no mesh intersections at 0.1 s intervals. This cannot exclude contact between samples. Real servo heat, compliance and floor friction remain unverified.

```bash
python -m scripts.inverted_trot --replay --cycles 8
python -m scripts.inverted_trot --replay --cycles 8 --period .6 --lift 8 --audit
python -m scripts.inverted_trot --replay --cycles 8 --period .6 --lift 8 --imu
```

Use --mu .35 or --mu .9 for the other surfaces. The audit requires VTK.

[MiNI-Q](https://arxiv.org/html/2603.11537v2) demonstrates inverted locomotion with unrestricted joints. The LX16A has limited travel, so this implementation retains a separate inverted stand and mirrored IK. [Vestibular feedback research](https://doi.org/10.1016/j.robot.2018.10.002) motivated trying proportional tilt correction. These gains are experimental for ME193.

## Steam Deck paired driving

Update and restart both devices. In Drive, release L1 and select **22 Inverted fast D** (or **21 Inverted D**) under **Forward / backward**. Under **Left / right**, select **23 Inverted pivot**. The second selector shows compatible pivots installed on both devices. A disabled selector can indicate an older Pi service or a primary gait without a compatible pivot.

Support the inverted robot, arm, complete Trot Stand, and start at 50%. Hold L1. Push the left stick up or down to walk, or left or right to pivot. The touch pad works the same way. For the first test, center the stick between movements. Diagonal input chooses the stronger axis and keeps the previous selection near a tie. The right stick still controls the arm.

The Pi retains the pair until a new selection or service restart. Compatible walking gait changes keep the pivot. Choose **Use gait default** to remove the pairing. Path steps also use the selected pivot for left and right, counting cycles at its own frequency. The IMU is optional.

## 23 Inverted pivot (standalone)

Select 23 with the stick centered. Support the inverted robot for Trot Stand, then start at 50% and use the turn axis left or right in short pulses. This is a dedicated pivot. Forward input also requests the default left turn and backward requests right. Return to 21 or 22 for straight driving. Selecting 23 alone never initiates motion.

The turn uses a 36 mm outward sweep, 6 mm lift and 0.60 s nominal period. The two diagonals alternate support. Mirroring the leg targets reverses yaw while keeping the lift timing. There is no heading lock.

Five-cycle MuJoCo replay with feedback off gave these heading changes in degrees. Left is positive.

| Friction | Speed setting | Left | Right |
|---|---|---:|---:|
| 0.35 | 100% | +14.81 | -16.66 |
| 0.60 | 100% | +6.15 | -7.03 |
| 0.90 | 100% | +3.64 | -5.74 |
| 0.60 | 50% | +7.78 | -8.10 |

Allow clearance behind and beside the robot. At 50% on the middle surface the robot backed up 0.65 cm left and 2.13 cm right over five cycles. On the slippery surface at full speed it backed up as much as 7.45 cm. Use visual feedback to decide when to stop.

```bash
python -m scripts.inverted_trot --replay --turn left --period .6 --stroke 36 --lift 6 --cycles 5 --scale .5
python -m scripts.inverted_trot --replay --turn right --period .6 --stroke 36 --lift 6 --cycles 5 --scale .5
```

## Front slip and hip travel (24 through 26)

For the first floor test, select **24 Inverted traction** for forward/backward and **25 Inverted tight pivot** for left/right. Support the robot during Trot Stand. Try short pulses at 50% and compare at 75% on the same surface. Center the stick between movements. Watch for rear toe drag and front knee tracking errors. Keep space on all sides. Return to 22 and 23 for comparison. All three new gaits are experimental and use the existing inverted stand checks.

* **24 Inverted traction** uses a 282 mm stance depth, a 0.60 s period and 8 mm lift. Front and rear stance strokes are 42 and 64 mm. The front contact path is centered 45 mm ahead of the hip instead of 60 mm. The rear path is centered 55 mm behind its hip. The smaller front sweep reduces the sliding demand there and the rear legs do more of the driving. The load redistribution comes from foot placement. There is no foot force sensor.
* **25** shortens the fore-aft footprint by moving each contact center 40 mm toward the chassis center relative to 23. The sweep is 30 mm with 4 mm lift over 0.76 s. This reduces resistance to yaw but leaves less toe clearance. Some sideways sliding is necessary for these planar legs to turn. Use short pulses and observe heading, especially on uneven floors.
* **26 Inverted wide D** uses a 280 mm stance depth, 64 mm strokes on both ends and 10 mm lift. The front and rear hip excursions rise from about 8 degrees each on 22 to 11.5 and 10.3 degrees. Try this after testing 24 if speed matters more than slip. Watch knee tracking during the wider stroke.

### Foot trim on 24 and 26

Update both the Pi and Deck together so the gait fingerprints match. The original 285 mm depth put the rear tips beyond the leg's reach at −5 mm trim near the end of the stance. Reducing the depth leaves room for the full ±5 mm trim range and up to 2 mm of IMU correction. The horizontal paths, lift and timing are unchanged. The controller still checks calibrated joint limits.

### Earlier simulation with less front grip

The table and plate checks below use the original 285 mm versions of 24 and 26. Speed, slip and physical clearance at the revised depths still need verification.

These are MuJoCo controller replays with assumed front friction 0.30 and rear friction 0.60, no canopy, no IMU correction. The coefficients have not been measured. Front load is the front share of normal impulse. Slip is mean horizontal contact speed weighted by normal force, sampled at 200 Hz. It excludes airborne time. Compare at the same speed setting. Each 50% and 75% trial used four cycles, each 100% trial used five.

| Speed | Gait | Travel cm/s | Front load | Front slip cm/s | Peak tilt |
|---|---|---:|---:|---:|---:|
| 50% | 22 | 7.24 | 65.4% | 4.68 | 2.54 deg |
| 50% | 24 | 6.60 | 70.2% | 3.64 | 3.28 deg |
| 50% | 26 | 8.56 | 68.6% | 5.99 | 4.08 deg |
| 75% | 22 | 9.77 | 64.8% | 6.21 | 2.29 deg |
| 75% | 24 | 10.26 | 69.6% | 5.83 | 3.03 deg |
| 75% | 26 | 13.51 | 67.4% | 8.46 | 3.18 deg |
| 100% | 22 | 11.83 | 65.1% | 7.09 | 2.24 deg |
| 100% | 24 | 13.02 | 70.2% | 6.84 | 2.98 deg |
| 100% | 26 | 16.74 | 68.9% | 9.89 | 3.22 deg |

At 50%, four cycles of 25 yielded 15.75 degrees left and 14.94 degrees right. Four cycles of 23 yielded 9.90 degrees left. At equal friction 0.60 and 100%, five left cycles yielded 28.61 degrees on 25 and 6.15 degrees on 23. The new pivot takes longer per cycle. No plate intersections appeared in a sampled first-cycle audit of each new gait. This does not guarantee physical clearance.

To simulate the revised gaits at full speed, run these commands from the project root with the simulation dependencies and fixed-tip meshes in `artifacts/tonight`. Omit `--depth` to use the original 285 mm geometry.

```bash
python -m scripts.inverted_trot --replay --cycles 5 --period .6 --lift 8 --front-mu .3
python -m scripts.inverted_trot --replay --cycles 5 --period .6 --lift 8 --depth 282 --center 50 --shift 5 --stroke 64 --front-cut 22 --front-mu .3
python -m scripts.inverted_trot --replay --cycles 5 --period .76 --lift 4 --center 20 --stroke 30 --turn left
python -m scripts.inverted_trot --replay --cycles 5 --period .6 --lift 10 --depth 280 --center 54 --shift 6 --stroke 64 --front-mu .3
```

## R1 magnetic heading

With the Pi and Deck updated and audio and speech enabled, tap **R1** once to hear the direction the arm end faces. The Deck reads three digits clockwise from magnetic north. East is 090°, south is 180° and west is 270°. This works while disarmed and with leveling off.

The Pi checks for the optional [LIS3MDL](https://www.st.com/resource/en/datasheet/lis3mdl.pdf) on the [Adafruit 4517](https://www.adafruit.com/product/4517) and uses the same mounting axes as the accelerometer. Missing, stale or implausible samples give “Heading unavailable.” The estimate compensates for tilt but has no magnetic calibration or local declination correction. Check the reading against a compass with the robot stationary. Nearby steel, magnets and motor currents can shift it. Gyro calibration does not correct magnetic interference.

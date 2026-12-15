# Inverted walking with the LSM6DSOX

Use the forward120 fixed-tip profile on both the Pi and Deck. This experiment assumes no canopy. Keep normal tracking, electrical travel and Trot Stand checks enabled. The IMU is optional. There is no automatic flip, fall arrest or yaw control.

## Check the sensor first

With motor power off, enable I2C on the Pi and install the optional dependencies in the robot environment. The diagnostic only reads I2C. INT is unused.

```bash
cd ~/ME193
sudo raspi-config nonint do_i2c 0
.venv/bin/python -m pip install '.[imu]'
.venv/bin/python -m me193.robot.imu 1 -2 -3
```

The example assumes the board's X points forward, Y points right and Z points down **when the robot is inverted**. The three arguments select which signed sensor axes point forward, left and up in the walking orientation. For X forward, Y left, Z up use 1 2 3. Both accelerometer and gyro use the same right-handed mapping. The driver probes 0x6A then 0x6B.

Hold the inverted chassis level and motionless through 100 samples at startup. Once ready, lift the left side to check for positive roll, then lower the nose to check for positive pitch. Check both signs and verify it returns near zero. Stop the diagnostic with Ctrl+C. If the device is offline, check the I2C bus, user permissions and chip marking. A LIS3MDL alone cannot provide tilt.

## First walk

To enable measurements, merge these two fields into the existing configs/robot.local.json on the Pi, substituting the verified axes. Preserve all calibration fields. Restart me193-robot.service while supported and disarmed. Keep the chassis still for calibration. The service reports imu.state, roll_deg and pitch_deg in UDP telemetry.

```json
{"imu_axes": [1, -2, -3], "imu_level": false}
```

Start with 21 Inverted D. Support the inverted chassis, select the gait, use Trot Stand and check all tips and wiring before applying forward input. Begin at 50% with short runs on a level surface. Repeat for 22 Inverted fast D. Stop for toe dragging, binding, unexpected lean or a tracking fault. At 50% gait 22 takes 1.2 s per cycle. The table below uses 100%.

Only after verifying the axes, setting imu_level to true and restarting enables experimental feedback during inverted walking. It adjusts reach up to 2 mm before normal slew limiting. A missing or stale sample (over 80 ms) restores open-loop targets. The filter uses a 0.5 s time constant and rejects accelerometer corrections during large specific-force changes. It cannot separate all translational acceleration from gravity. Set imu_level back to false for monitoring only.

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

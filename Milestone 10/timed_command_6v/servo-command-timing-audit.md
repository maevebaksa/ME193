# Servo command timing versus the reserve simulation

This is a read-only audit. No controller, simulator, archived gait, motor limit, or old result was changed. The existing faster system and the separate motor-reserve experiment must remain distinct.

## Confirmed implementation mismatch

The hardware path is `Runtime.tick()` in `me193/robot/runtime.py:360`. The nominal loop period is 20 ms (`run_control_loop`, line446), but each tick measures actual elapsed time and caps it at100 ms. Locomotion advances its phase and limits each target change to `gait_rate * dt` relative to the **last commanded position**, not measured servo feedback. Line417 calls `hardware.move(targets, duration_ms=round(dt*1000))`.

`LX16Hardware.move()` in `me193/robot/hardware.py:200` validates all targets, updates the commanded-position cache, then sends each motor separately with its supplied duration. The call at line211 is `servo.move(angle, time=duration_ms)`. In `lx16a.py:206`, `wait=False` is the default; line236 constructs command1 (`SERVO_MOVE_TIME_WRITE`) with angle and time. This is not an instantaneous-position command. Position is quantized into0–1000 units for0–240°, or0.24° per unit. The serial bus is115200 baud. Ten-byte commands take about0.868 ms each on an8N1 wire, so eight leg writes span about6.94 ms in total, with about6.08 ms between first and last completion, before USB/OS latency. The code does not use buffered simultaneous start.

The manufacturer's protocol specifies that command1 starts immediately and moves from the current angle to the specified angle at uniform speed over the supplied time. See [Hiwonder Bus Servo Communication Protocol, printed page4, command1](https://engineering.purdue.edu/477grp4/Team/journal/img%20-%20Juho/week7/servo%20bus%20protocol.pdf). The protocol establishes intended motion semantics; it does not document internal servo gains, trajectory replanning under repeated commands, acceleration limits, or achievable loaded tracking.

By contrast, `me193/sim/runner.py:185–192` samples a target every20 ms and assigns it directly to `data.ctrl`, holding that endpoint until the next control tick. The motor dynamics use assumed position-actuator gains `kp=18`, `kv=.7` in the model XML. There is no internal20 ms timed-motion reference generator. `me193/sim/motor_reserve.py:55–57` evaluates `ctrl - actuator_length` and corresponding raw affine PD demand after every2 ms physics step. It therefore measures error to the **new endpoint immediately**, not error to an internal timed-motion reference.

The observer already estimates requested speed from command changes over20 ms, not a spurious2 ms derivative. That part is intentional and is not the mismatch. It additionally uses the smaller available torque at actual speed and requested mean speed, a conservative modeling choice rather than identified servo behavior.

## Why the new gates can reject otherwise useful motion

The3° RMS and6° peak tracking thresholds were selected research criteria, not LX16A manufacturer specifications or measurements. Their interpretation depends on which reference is tracked.

For an illustrative ideal uniform move by0.1 rad over20 ms (the5 rad/s target-rate ceiling), perfect tracking of the internal ramp still has endpoint error falling from5.73° to zero. Continuous-time endpoint RMS error is3.31°. At the simulation's ten post-step samples2,4,…,20 ms, it is approximately3.06° with a5.16° sampled peak. Thus even perfect ramp tracking can exceed a3° endpoint-RMS criterion. This is a kinematic illustration, not a new robot simulation or evidence that the existing fast gait would pass.

An instantaneous0.1 rad target step also adds1.8 N m of proportional demand at kp18 before motion or damping, compared with1.471 N m estimated stall torque and1.177 N m at80% of zero-speed capacity. A timed reference distributes that change over the command interval. On the other hand, real servo motion also needs acceleration and load torque; smoothing a reference does not remove those physical requirements or guarantee more speed.

Separately, near-static gravitational support with kp18 and no integral/feed-forward action needs a position error to create torque. A sustained3° error corresponds to only0.942 N m proportional torque. This can make the tracking criterion more restrictive than the80% stall criterion even without any command discontinuity. Actual LX16A control law and loaded stiffness have not been identified, so neither assumed gains nor tracking thresholds establish a physical maximum robot speed.

## Isolated tests recommended before changing conclusions

1. Preserve the held-target runs exactly. Create a separate explicitly versioned command-emulation study with the same mass, collision geometry, motor envelope, gains, timestep, and gait. Compare held endpoints against a timed uniform reference. Report both reference-tracking and endpoint-tracking errors, rather than redefining old pass/fail results.
2. Treat ramp-from-last-reference and ramp-from-current-measured-angle as separate hypotheses until firmware behavior is measured. The protocol says current angle, but does not fully specify how an interrupted command is replanned. Resetting a hypothetical pure-PD ramp to the actual angle each20 ms also erases its existing gravity-support position error; without identified integral or feed-forward behavior, that experiment could under-support the robot and is not a faithful firmware model by definition. Preserve the20 ms arrival schedule,0.24° quantization and sequential bus delays in an additional interface-fidelity check.
3. Keep raw PD demand, applied torque, speed-dependent capacity, actual locomotion, foot lift, body contacts, stability and joint margins together. A lower tracking number alone cannot qualify a gait. Requested-speed estimates must follow the emulated ramp, not the jumps between endpoints.
4. With explicit hardware testing authorization and suitable support, log command timestamps and physical servo angles for small unloaded and known-load moves at6 V, including repeated20 ms commands. Fit response/gains and timing from data; do not raise kp merely to improve a score. Position feedback polling itself consumes bus time and must be measured separately.

The defensible present conclusion is that the reserve experiment optimized against additional strict, partly uncalibrated modeling criteria. Its0.89 cm/s result is not evidence that the physical robot cannot perform the preserved faster gait, nor evidence that the faster gait has measured torque reserve or thermal qualification.

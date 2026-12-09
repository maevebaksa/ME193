# Adjusting the 120 degree servo midpoint

![Servo center trim dialog](images/servo-center-trim.png)

Open **System → Servo center trim** in the native Python controller. Connect to the robot, disarm, and select a joint. The field shows that robot's current saved center as an offset from 120 degrees; it does not assume every joint was originally centered at 120.

1. Support the robot with its legs clear.
2. Enter a small correction. **+2°** means that joint zero commands **122°**; **−2°** means **118°**. The sign follows the servo's electrical angle, including on reversed joints.
3. Press **Save center — no movement**. This saves only the selected joint's software `zero_deg` in the Pi runtime's configuration file. It does not change the servo ID, write a firmware offset, arm the robot, or command motion.
4. Open **Servo diagnostics**, enable manual positioning, arm, and explicitly **Send 0 radians** for that joint to check its alignment. Disarm before another adjustment and use **Reload current center** before editing again.
5. Use **Home** before starting gait playback. The new coordinate origin can place a previously cached joint position outside its logical limits; the software does not hide that by clamping its reported position.

**Reset offset to 0°** only edits the field; Save is still required. It sets the center to 120°, which may differ from a custom center you had previously calibrated. Note the original value before changing it.

The same mapping applies to manual positioning, Home/Startup and gait playback:

`servo angle = zero_deg + direction × joint angle in degrees`

The runtime rejects changes while armed, stale edits, nonfinite values, and centers that put either configured joint limit outside 0–240° electrical travel. A failed configuration write leaves the live calibration unchanged. Your physical joint limits still need to match the mechanism after trimming.

Both the Deck controller and Pi runtime need this software update. The Pi configuration remains authoritative; changing a Deck-side config file alone does not calibrate the robot. No gait files or simulation models need to change for this mechanical alignment correction.

The dry-run controller uses the same workflow. Drive-demo centers survive restarts when the underlying profile is otherwise unchanged. A different base profile resets the demo drive configuration, and motor-assignment practice remains a separate demo configuration. Existing measured hardware calibration is never copied from the demo.

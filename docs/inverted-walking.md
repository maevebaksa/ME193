# Inverted walking on the fixed tips

Use the matching Pi and Deck versions. Both gaits assume the canopy is absent and the chassis is rolled 180 degrees around its front-to-back axis. The arm stays under separate control. Simulation assumes it starts at zero. The controller cannot sense which way up the body is.

1. With the robot disarmed and supported, turn the chassis upside down and keep the legs clear. Select **21 Inverted D** or **20 Inverted trot**. Selection alone never starts these gaits.
2. Set speed to **25%** for the first trial. Arm, then press **Trot Stand**. Allow five seconds for positioning. Verify the actual leg motion, cable slack and arm clearance while supported.
3. Use the forward stick. The gait supports forward and backward travel. Turning is disabled. Disarming resets the stand requirement.
4. To return to upright walking, support and disarm the robot, restore upright orientation, select an upright gait, then arm and use Stand.

The gait uses the opposite knee bend with the same configured electrical travel and joint rate bounds. Positive foot trims still raise each tip. No calibration reversal is needed for inversion alone.

Both gaits command 285 mm depth, 50 mm planted travel, 10 mm lift and a 0.9 s nominal period. Gait 20 retains the original 60% stance. Gait 21 uses a 54% stance, a quintic horizontal return and a rounded lift. Foot velocity and acceleration match the planted stroke at both ends of swing.

## Reproduction

Run from the project root with the simulation dependencies and the four fixed-tip STL files in artifacts/tonight. VTK is needed for the optional surface audit.

```sh
python -m scripts.build_inverted
python -m scripts.inverted_trot --replay --original
python -m scripts.inverted_trot --replay --video --audit
python -m scripts.inverted_trot --replay --scale .25
```

The model uses estimated torque, inertia and friction. The surface audit samples the two plates against leg and arm meshes every 100 ms for the first walking cycle. It does not simulate the physical flip, stand transition, wiring or every possible arm pose. The simulation starts in the planted stance. The replay uses the Pi controller with ideal feedback transport.

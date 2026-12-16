## Separate left and right turns at 50%

Update both the Deck and Pi. On Drive, select Walk 26, then Left turn 46 and Right turn 41. Set both speed controls to 50% or lower. The speed settings are independent for walking and turning, with a shared speed for both turn directions. No hard cap is applied.

Right turn defaults to Same as left for existing pairs. Choose a left pivot first to enable the right selector. Selecting Use gait default under Left turn clears both custom pivots. Manual driving and scripted turns use the same saved choices.

Support the inverted robot for Trot Stand. Compare short left turns with 41 and 46 on the same surface. Keep 26 for this comparison. Then try Walk 45 with the same turn choices. Check for toe dragging and lateral drift. Stop if the feet catch. Gait 45 requires all foot trims to be at least -3 mm.

| Gait | Change from baseline | Period at 50% before adaptive slowdown |
| --- | --- | --- |
| 45 Wide plus | 26 with 72 mm stroke instead of 64 mm | 1.20 s |
| 46 Low sweep | 41 with 90 mm stroke, 44 mm center and 6 mm lift | 1.20 s |

Run `python -m scripts.screen_half_speed` in the simulation environment for 7.2 s comparisons with adaptive tracking, 2.6 degrees of joint play, no canopy and leveling off. In one run across four friction and gain settings, 45 advanced faster than 26 and 46 produced more left yaw than 41. Lateral drift increased in some cases. The model already predicts strong left yaw with 41, so the physical left-turn problem remains unexplained. These are experimental options.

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


## High steps and turning with fixed tips

On both devices use the updated forward120 catalog. Support the inverted robot, select 28 under Walk, 29 under Left turn and Same as left under Right turn, then use Trot Stand. Start at 50% with the IMU correction off. Use separate forward and sideways inputs. Stop if the legs bind. The two choices share the same stance depth. Try 30 for a sweeping turn.

| Selection | Depth (mm) | Planted stroke (mm) | Lift (mm) | Full-speed period (s) |
| --- | ---: | ---: | ---: | ---: |
| 26 Wide D | 280 | 64 | 10 | 0.60 |
| 27 High D | 288 | 68 | 16 | 0.78 |
| 28 Long D | 286 | 78 | 16 | 0.86 |
| 29 High pivot | 286 | 78 opposite on each side | 16 | 0.86 |
| 30 Arc | 286 | 78 outside, 11.7 opposite inside | 16 | 0.86 |

Negative trim extends a leg. The Pi rejects trims below -3 mm for 27 and below -2 mm for 28 through 30, including the paired turn. The nominal tip paths stay at least 5 mm outward of the hip. This describes commanded geometry only. Servo lag, actual zero offsets, balance and body contact can change the physical path.

Backward on inverted walks 20–28 exchanges front and rear joint trajectories on each side at the same phase. Trims and IMU corrections stay with the physical leg. Pivot directions still mirror left and right. See [IMU setup](inverted-imu.md).

Four nominal cycles of MuJoCo replay at equal friction 0.6, no canopy, no IMU and 100% speed produced 50.7 cm forward for 27 and 58.0 cm for 28. The periods differ. Backward travel was only 10.6 and 17.5 cm for 27 and 28. In a separate 50% replay starting from the 28 stand with 29 paired, left yaw was 39.6 degrees and right yaw was 22.9 degrees in magnitude. Forward drift was under 1 cm and lateral drift was 6.4 and 2.7 cm respectively. These are predictions, with no physical validation.

To replay 28, run the following command. Append --backward for reverse, --turn left for standalone 29, or --turn right --inside .15 for standalone 30.

```sh
python -m scripts.inverted_trot --replay --cycles 4 --high-step --period .86 --depth 286 --center 51 --stroke 78 --lift 16
```

## 31 Inverted rear tuck

Support the inverted robot before selecting 31 and using Trot Stand. Check rear shank clearance while supported. Start with short straight commands at 50% and IMU correction off. Re-run Trot Stand when switching between 26 and 31 because their rear targets differ by 76 mm.

The front feet follow 26 exactly. The rear stroke centers move from 60 mm behind the rear hips to 16 mm ahead of them, toward the arm. Both ends keep the 64 mm planted stroke, 10 mm lift, 280 mm depth and 0.60 s period. The rear feet travel under the chassis for part of each step. The mechanical knee bend stays unchanged. Gait 31 runs each leg's path backward for reverse to keep the tuck at the rear.

In an equal-duration MuJoCo replay at 50% speed (9.6 s, friction 0.6, no canopy or IMU), 31 advanced 67.3 cm with 2.4 degrees peak tilt and 6.4 cm sideways drift. Gait 26 advanced 37.6 cm with 5.8 degrees peak tilt and 12.2 cm sideways drift. Adaptive tracking slowed 26 more. These are simulated results with nominal trims.

```sh
python -m scripts.inverted_trot --replay --period .6 --depth 280 --center 16 --shift -32 --stroke 64 --lift 10 --scale .5 --cycles 8
```

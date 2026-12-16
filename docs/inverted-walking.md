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

On both devices use the updated forward120 catalog. Support the inverted robot, select 28 under Forward / backward and 29 under Left / right, then use Trot Stand. Start at 50% with the IMU correction off. Use separate forward and sideways inputs. Stop if the legs bind. The two choices share the same stance depth. Try 30 for a sweeping turn.

| Selection | Depth (mm) | Planted stroke (mm) | Lift (mm) | Full-speed period (s) |
| --- | ---: | ---: | ---: | ---: |
| 26 Wide D | 280 | 64 | 10 | 0.60 |
| 27 High D | 288 | 68 | 16 | 0.78 |
| 28 Long D | 286 | 78 | 16 | 0.86 |
| 29 High pivot | 286 | 78 opposite on each side | 16 | 0.86 |
| 30 Arc | 286 | 78 outside, 11.7 opposite inside | 16 | 0.86 |

Negative trim extends a leg. The Pi rejects trims below -3 mm for 27 and below -2 mm for 28 through 30, including the paired turn. The nominal tip paths stay at least 5 mm outward of the hip. This describes commanded geometry only. Servo lag, actual zero offsets, balance and body contact can change the physical path.

Backward on inverted walks exchanges front and rear joint trajectories on each side at the same phase. Trims and IMU corrections stay with the physical leg. Pivot directions still mirror left and right. See [IMU setup](inverted-imu.md).

Four nominal cycles of MuJoCo replay at equal friction 0.6, no canopy, no IMU and 100% speed produced 50.7 cm forward for 27 and 58.0 cm for 28. The periods differ. Backward travel was only 10.6 and 17.5 cm for 27 and 28. In a separate 50% replay starting from the 28 stand with 29 paired, left yaw was 39.6 degrees and right yaw was 22.9 degrees in magnitude. Forward drift was under 1 cm and lateral drift was 6.4 and 2.7 cm respectively. These are predictions, with no physical validation.

To replay 28, run the following command. Append --backward for reverse, --turn left for standalone 29, or --turn right --inside .15 for standalone 30.

```sh
python -m scripts.inverted_trot --replay --cycles 4 --high-step --period .86 --depth 286 --center 51 --stroke 78 --lift 16
```

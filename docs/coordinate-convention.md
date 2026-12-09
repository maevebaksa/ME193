# Physical servo coordinates: outward at 120 degrees

The active hardware profile is `me193-hardware-outward120-v2`. At the calibrated electrical center, both links point **locally outward**: front legs toward robot +X, rear legs toward robot -X. Positive logical hip angle rotates down from that local horizontal. Positive knee angle bends the lower link further down relative to the upper link.

The current Pi configuration uses hip directions -1, knee directions +1, and arm directions +1, with electrical centers at 120 degrees. Migration preserves the actual local configuration's IDs, directions and trims rather than overwriting them. Servo command degrees remain `zero_deg + direction * degrees(logical_angle)`.

`me193/leg_coordinates.py` defines the shared dependency-free FK/IK and front/rear signs. Local planar FK is `x = upper*cos(hip) + lower*cos(hip+knee)`, `down = upper*sin(hip) + lower*sin(hip+knee)`. Robot X equals local X for front legs and its negative for rear legs. IK selects the positive-knee branch. This is a coordinate definition, not a physical clearance guarantee.

All three active files in `gaits/forward120` are retargeted from their original `gaits/cad-clearance` foot paths. Every keyframe retains its phase, cycle period, arm targets and hip-relative robot-space foot endpoint; rear robot X is negated before local IK. Joint interpolation between keyframes can differ from the original CAD interpolation. Source gait speed, torque-reserve and collision results do not certify the retargeted motion. Backward playback reverses the same periodic keyframes. Turning remains disabled.

Stand is unchanged: all legs use the same mean-length IK target, local X=0 and down=0.20 m, with arms at zero and a five-second requested transition. Its logical hip is about 36.62 degrees and knee about 97.74 degrees. This bent-knee pose does not mean the links are straight; electrical center and standing pose are different references. No claim of stability or clearance follows from a reachable foot endpoint.

The previous globally-forward mapping is preserved in `gaits/archive-forward120-global-x` and `configs/robot-forward120-v1.json`; it is not in the active gait directory. New gait IDs begin `hardware-outward120-`, and their new model ID prevents treating old uploaded trajectories as compatible. The migration writes a timestamped backup and atomically replaces local configuration only after electrical-range validation. It can render a service file but does not start hardware or install/restart the service itself. Electrical limits 0..240 degrees are not measured mechanical joint limits.

Validation checks every source keyframe with independent CAD FK, both signs of calibrated servo direction, the current physical direction configuration, periodic backward samples, invalid inputs, migration idempotence and archive separation. Hardware motion has not been performed by these tests.


For this profile, trajectory target transitions are limited along straight segments in local foot space, with hip/knee commands coordinated to obey joint-rate bounds. This removes the extra commanded foot-depth overshoot introduced by independent joint limiting; it is not a guarantee about actual servo interpolation, ground contact, or stability. Manual input cannot interrupt the five-second Stand movement, and completing Stand resets the gait phase. Old uploaded files belonging to a previous model are moved to a separate archive on migration rather than loaded with the new convention.

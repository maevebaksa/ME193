# Milestone 10: corrected timed-command experiment

This appendix is separate from the original system and its videos in `../mass_and_turns_v5`. No old controller, gait library, calibration, model or result was replaced. These results are conditional simulations using an assumed internal servo reference, not measured robot performance or a demonstrated physical speed ceiling.

| Motion | Sustained 60 s trial result | Peak torque-capacity utilization | Aligned RMS / peak error (degrees) |
|---|---:|---:|---:|
| Forward | 0.01391 m/s (1.391 cm/s) | 0.797 | 2.05 / 4.28 |
| Left | 0.6847 deg/s | 0.799 | 2.58 / 4.29 |
| Right | 0.3367 deg/s | 0.786 | 2.26 / 4.09 |

## Ready-to-use figures and movies

Each motion folder contains `video/gait.mp4`, `video/frame_sequence.png`, `video/one_cycle_sequence.png`, and `nominal60/centroid.png`, `motor_telemetry.png`, `motor_reserve.png`, `tracking_errors.png`. The JSON and telemetry files retain the exact numerical evidence. The figures folder explains the tracking correction and compares the reference assumptions. Formal optimizer folders provide learning curves and recorded proposals.

This ZIP is an additive appendix: extract it alongside the existing full milestone download. Use the existing v5 full URDF, link/joint illustrations, mass estimates and CAD images in `../mass_and_turns_v5/model` and its slide guide; geometry has not changed in this study. Mass remains an estimated 2.534 kg with four passive bracket-limited foot pins and grippy pads on all four feet and edges.

## What changed and what stayed fixed

Instead of applying a future endpoint instantly, the separate simulator advances an internal reference over each 20 ms move. Tracking error is evaluated against that reference at the same time; future-endpoint error is also plotted. The primary hypothesis continues from the previous internal reference. A second hypothesis restarts from measured position; its results are retained separately because actual firmware replanning is undocumented.

Nominal motor gains, mass, geometry, 6 V torque-speed estimate and hard thresholds remain unchanged: at most 80% estimated torque capacity, 3 degree RMS and 6 degree peak aligned error for every motor. Foot lift, body contacts, inversion, joint margins, drift and tilt must also pass. Startup is recorded separately and is not qualified. Sequential serial delays and command quantization are not included in these primary trials. CAD checks sample discrete poses, not continuous swept volumes.

## PowerPoint rubric mapping

- Screenshots, moving robot and video: motion video/frame sequences.
- Centroid and speed: centroid plots, metrics and telemetry. Milestone 9: m/s = cm/s / 100. Milestone 10: use cm/s directly. Turning speed is degrees/s and must not be mislabeled cm/s.
- Motor angle, speed and torque versus time: motor telemetry; additional reserve/tracking plots.
- Random search and hill-climber learning curves: formal study figures. Error bars describe between-seed variation, not physical measurement uncertainty. Use exact counts from the study accounting.
- Mass/inertia, collision, limits, FK/IK and full URDF: unchanged v5 model assets and prior slide guide.
- Reference and numerical sensitivities are modeling checks; they do not count as new terrain, damage or locomotion goals unless actually tested.
- Personal title details, physical photos, discussion-board and portfolio posts remain yours to supply. No posting points are claimed.

See the study notes for the measured comparison and remaining limitations. Steam Deck import uses the separate experimental demo package, not the original release gait channel.

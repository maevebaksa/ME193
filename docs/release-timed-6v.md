# Separate 6 V timed-command research

This prerelease preserves the original controller, robot runtime, calibration, gait library and normal update channel. It adds an isolated servo-reference experiment, constrained optimization evidence and a dry-run Steam Deck library.

The simulator now distinguishes tracking error against an interpolated 20 ms reference from error against a future destination. Actual firmware replanning and loaded servo response remain unmeasured. Physical mass, geometry, gains and the estimated 6 V torque-speed envelope are unchanged; reserve and tracking gates were not relaxed.

Selected 60-second simulations achieve **1.391 cm/s walking**, **0.685 degrees/s left**, and **0.337 degrees/s right**. They pass the fixed steady-gait gates at both 2 ms and 1 ms simulation timesteps, with sampled CAD checks and independent motor-data audits. The conservative right turn has about 6.9 cm maximum drift; tighter alternatives failed the longer numerical check and remain archived. Startup remains separately reported and unqualified. No physical performance or tipping guarantee is claimed.

## Downloads

- **ME193-timed-6v.zip:** separate experimental gait data, matching uncalibrated demo profile and Linux launcher. Requires your existing ME193 Python installation.
- **ME193-Milestone-9-timed-6V.zip** and **ME193-Milestone-10-timed-6V.zip:** additive slide assets: movies, frame sequences, speed calculations, centroid/motor/reserve/tracking plots, optimizer learning curves, exact evidence and rubric guide. Keep the original full milestone downloads for unchanged URDF/CAD/model assets.

In Steam Deck Desktop Mode, extract the gait folder into Downloads and run:

```sh
bash ~/Downloads/ME193-timed-6v/launch-demo.sh
```

Choose an EXPERIMENT gait while disarmed, Upload & select, then arm the local demo, Home/Startup, and play Forward cycles. Dedicated LEFT/RIGHT trajectories also use Forward playback. This launcher never connects to the physical robot. Real use requires separately commissioned matching v5 profiles on Deck and Pi.

The study records 72 formal random-search/hill-climber evaluations and 61 separately counted baseline, screening and refinement simulations. Full-minute validation, finer-timestep checks and video replays are additional. These are the best tested qualifying candidates in this search, not a global optimum.

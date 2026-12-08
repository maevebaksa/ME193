ME193: separate 6 V timed-command experiment

This package contains gait DATA, not a replacement controller. Requires your
existing ME193 Python installation. It preserves the old gait folder/config.

Steam Deck Desktop Mode:
1. Extract this entire folder, for example ~/Downloads/ME193-timed-6v.
2. Open Konsole and run:
   bash ~/Downloads/ME193-timed-6v/launch-demo.sh
   If your checkout is elsewhere, prefix with ME193_REPO=/path/to/ME193.
3. On Drive, select an EXPERIMENT gait while disarmed; Upload & select.
4. Arm the local dry-run robot, use Home/Startup, then play Forward cycles.
   A LEFT/RIGHT gait already contains that turn; use Forward to replay it.
   Counts are cycles, not centimetres or degrees. Joystick turns are disabled.
5. Close this app and use your original launcher to return to the old system.

The demo displays commands/telemetry; it is not a live MuJoCo viewer. View the
milestone movies to see the physics simulation. The script always uses --demo
and connects to its own local simulated runtime, never the physical robot.

Manual library reload: System > Reload gait library. Path > Import imports
mission paths, not gait files. This experiment is not the normal latest-release
gait channel; leave automatic gait downloads off in this separate profile.

Hardware use requires a separately commissioned matching v5 profile on both
Deck and Pi, measured servo calibration and validation of loaded response.
Do not change a v5 gait's model_id to bypass the old v4 profile's rejection.
No calibrated profile or hardware-qualified gait is supplied here.

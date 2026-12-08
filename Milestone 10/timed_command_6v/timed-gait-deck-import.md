# Import the separate experimental gait library on Steam Deck

The old ME193 app and gait library stay available. The experimental package contains individual gait JSON files, a matching uncalibrated v5 demo profile, and a launcher that always starts an isolated local dry-run robot. It does not replace the installed app or connect to the physical robot.

## Try the separate package

After downloading the completed `ME193-timed-6v.zip`, switch the Deck to Desktop Mode and extract its folder into `~/Downloads`. In Konsole, run:

```sh
bash ~/Downloads/ME193-timed-6v/launch-demo.sh
```

The launcher expects the installed project at `~/ME193`, with its `.venv`. If yours is elsewhere:

```sh
ME193_REPO="$HOME/path/to/ME193" bash ~/Downloads/ME193-timed-6v/launch-demo.sh
```

On **Drive**, keep the demo disarmed, choose an **EXPERIMENT** gait and press **Upload & select**. Then arm the local demo, use **Home** or **Startup** to apply that gait's initial leg/arm pose, and play **Forward** cycles. For a dedicated **Turn LEFT** or **Turn RIGHT** gait, Forward plays the complete turning trajectory. Joystick turn commands are disabled because they would transform the already optimized turn. Counts mean cycles, not centimetres or degrees.

The app's dry-run preview displays command/telemetry behavior; it is not the MuJoCo physics viewer. The new milestone movies show the simulated motion. Close the experiment and use your original launcher to return to the old system. Its state, calibration and gait files are separate.

## Load JSON files manually

The native app has no gait-file Import dialog. **Paths → Import** loads a mission path, not a gait. To load individual gait files, place them in a separate directory and launch the app with that directory and a matching model profile:

```sh
python -m me193.controller --demo --fullscreen \
  --config /path/to/experiment/robot-demo.json \
  --gaits /path/to/experiment/gaits \
  --state-dir "$HOME/.config/me193-timed-6v-experiment"
```

If you add files while it is open, use **System → Reload gait library**. The new research gaits use `me193-cad-mass-v5`; the old v4 profile correctly rejects them. Do not change model IDs to bypass that check. Keep automatic gait downloads off for this separate experiment; the original latest-release channel remains distinct.

## Later, transfer to the physical robot

Both Deck and Pi need matching v5 profiles with the real servo IDs, directions, zeros and measured joint limits. The supplied demo profile is deliberately uncalibrated; it must not overwrite your existing `robot.local.json`. Preserve that original configuration and create a separate commissioned configuration for the experiment.

With matching profiles and the Pi disarmed, **Upload & select** sends validated gait data over the existing acknowledged Wi-Fi UDP link. Upload and selection do not arm or start motion. Home/Startup and subsequent motion are explicit actions. The fixed 6 V command ceiling and runtime checks still apply. These simulations do not identify the actual servo controller, and no physical testing has been performed by the export.

The current app selects one gait at a time. A mixed path that automatically changes between independently optimized walking and dedicated-turn libraries is not implemented; manual gait selection is required between those trajectory types. The original controller's existing turn behavior remains available in its separate library.

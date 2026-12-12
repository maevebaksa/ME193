# Install ME193 in the Steam Deck Games menu

The installer creates **ME193 Robot**, a native Python application, in the Desktop application menu. Add that application to Steam once, then launch it from Gaming Mode's **Library → Non-Steam** section. This follows [Valve's documented non-Steam application flow](https://help.steampowered.com/en/faqs/view/671A-4453-E8D2-323C); no Steam library files are edited by the installer.

## Install in Desktop Mode

On the Deck, choose **Steam → Power → Switch to Desktop**, open **Konsole**, then run:

```bash
curl -fL https://raw.githubusercontent.com/maevebaksa/ME193/main/scripts/bootstrap-deck.sh \
  -o /tmp/me193-deck-install.sh &&
bash /tmp/me193-deck-install.sh
```

Do not use sudo. The installer downloads a small checkout to `~/ME193`, installs managed Python 3.12 and controller dependencies in your home folder, and creates the application entry and icon. It does not disable SteamOS's read-only protection, change OS packages, or install the Pi hardware/simulation dependencies. It uses [uv's home-local installer](https://docs.astral.sh/uv/configuration/installer/) without changing your shell profile.

Existing `.venv` installations are preserved. The Deck-specific environment is `~/ME193/.venv-deck`. Rerunning the installer updates its dependencies and shortcuts while preserving preferences and calibration. Close ME193 before updating. Existing checkout edits or divergent history are reported rather than overwritten. To install from an already updated checkout:

```bash
cd ~/ME193
bash scripts/install-deck.sh
```

## Add it to the Steam library once

1. Open Steam in Desktop Mode.
2. Select **Games → Add a Non-Steam Game to My Library**.
3. Check **ME193 Robot**, then **Add Selected Programs**.
4. Return to Gaming Mode and open **Library → Non-Steam → ME193 Robot**.
5. Use a **Gamepad** Steam Input layout. Leave **Force the use of a specific Steam Play compatibility tool** unchecked: this is a Linux app and does not use Proton.

If the application is not listed yet, close and reopen the Add a Non-Steam Game dialog. As a fallback, select **Browse**, choose `/usr/bin/bash`, then edit that shortcut's name to **ME193 Robot**, Target to `/usr/bin/bash`, and Launch Options to `"/home/deck/.local/share/me193/launch-robot.sh"` (substitute your home directory if your username is not `deck`).

## Connect and drive

The launcher opens the live robot controller in fullscreen, with the matching CAD-clearance profile and original gait library. In **System**, enter your Pi's Wi-Fi address, port **19300**, and shared token from the Pi's `~/.config/me193/environment`, then Connect. After SSH retrieval or a successful robot connection, the address, port, and token are remembered in `~/.config/me193-hardware/pairing.json` (owner-only permissions on SteamOS). SSH credentials are saved after successful pairing or a successful Pi update in an owner-only local file. Tokens are not placed in Steam shortcuts or ordinary controller preferences. Use **Forget token** to remove the saved pairing; this does not disconnect an active session.

The older straight-priority trot, tucked-arm speed trot and hand-coded crawl are available. While disarmed, select a gait and **Upload & select**, then **Arm → Home** and drive. The fast trots keep their turning restriction. Starting the app does not arm or command the robot.

Hold **L1** for manual motion. The left stick moves the robot; the right stick moves the arm. **A** activates the focused menu control, hold **X** to pump, let go to hold pressure, **Y** releases, and **B** stops. Backgrounding the app stops control heartbeats; the Pi watchdog remains responsible for stopping motion on a lost connection.

For an isolated dry run instead of the live robot, launch from Konsole:

```bash
bash ~/.local/share/me193/launch-robot.sh --demo
```

## Installed files and troubleshooting

- Application entry: `~/.local/share/applications/me193-robot.desktop`
- Launcher and icon: `~/.local/share/me193/`
- Python tools: `~/.local/share/me193-tools/`
- Controller state and log: `~/.config/me193-hardware/`

If it closes immediately, inspect:

```bash
tail -n 80 ~/.config/me193-hardware/controller.log
```

The installer checks that Qt and pygame import successfully, but that is not a complete test of the Deck's display or Steam Input environment. This package has not been exercised on your physical Deck by the installer author. Report an import/display error rather than disabling SteamOS protection or installing random system packages.


### Pair without copying the token

Update by rerunning the Deck bootstrap installer, which also installs the SSH dependency. In **System → Pair over SSH**, enter the Pi address, the SSH username used to install the robot, and its SSH password. SSH port defaults to 22. Press **Get token**. On first use, confirm the Pi's SSH key fingerprint with **Trust this Pi & pair**. Known keys are checked on later connections; a changed key is rejected.

The controller reads `~/.config/me193/environment` from that Pi account, connects to the robot over UDP, and saves the token even if the robot UDP service is not running yet. Future launches restore the address, UDP port, and masked token and connect automatically. Pairing never arms or moves the robot. SSH must be enabled on the Pi. The token file is private local storage, not encrypted storage.


### Update from the app

Press **System → Update application**. The controller confirms disarm if connected, downloads the latest official main branch, installs controller dependencies in its own Python environment, checks imports, refreshes the Games launcher, and **restarts automatically** with the same launch options. No terminal or installer is needed for subsequent application updates. Saved pairing, paths, and calibration remain in place. The saved connection is restored automatically after restart; the robot is not automatically armed.

Progress appears in the app. Failed updates do not restart; correct the reported problem and press the button again. Retrying also repairs dependencies when the source is already current. Locally edited tracked files or divergent Git history stop the update without overwriting your changes. While updating, robot movement and normal app exit are blocked; emergency stop remains available.

Older versions whose update button only displayed a script instruction need one initial source refresh (`cd ~/ME193 && git pull --ff-only`) and a relaunch to obtain the working updater. After that, the button handles dependency installation and automatic restart.


### Update the Pi from the Deck / corrected 120-degree gaits

First press **Update application** to install the current Deck app. Then use **System → Update Pi**, enter the Pi's SSH username and password, and press **Update Pi** in that panel. Pair over SSH first if the host is not yet trusted. The SSH account must own the robot installation and have sudo permission with the same password. The update stops the robot, updates software/dependencies, backs up the private configuration/service, activates the corrected gait library, and verifies the restarted service and UDP listener. It restarts disarmed. The Deck reloads the matching profile automatically. Successful SSH credentials are remembered locally.

The physical reference is now: both links straight robot-forward at electrical center (120 degrees plus trim). The previous CAD reference already had bent knees. The three existing v4 gait trajectories were retargeted using their original foot paths and timing, choosing the positive-knee branch in the physical reference. Old gaits remain under `gaits/cad-clearance`; corrected copies are under `gaits/forward120` with `(corrected 120 reference)` in their names. Old simulated speed/stability/clearance results do not validate this new physical branch. Test with the body supported first.

Migration preserves servo IDs, direction reversals, trims, GPIO assignments, and the token. Joint bounds now correspond to electrical **0–240 degrees**, not measured mechanical clearance. Diagnostics presents raw servo degrees for this profile. Home/Stand uses one symmetric straight-reference IK stance, rather than a gait frame. Drive contains controls and live status without the static instructions under the sticks.

If an update fails after the service has stopped, it reports the phase and leaves the service stopped. Correct the reported issue and retry Update Pi. It does not reset or overwrite tracked local source edits.


SSH credentials are stored per Pi address and SSH port in `ssh-credentials.json` inside the controller state directory (`~/.config/me193-hardware` for the Deck launcher). This is an owner-only file on SteamOS, **not encrypted storage**. Pairing and Update Pi autofill the saved username/password. Failed authentication does not replace saved credentials. Use **Forget SSH password** in either SSH panel to remove the saved entry for that Pi.


Corrected-profile testing defaults to `gait_speed_scale: 0.25`: cycle progression and leg-transition slew run at quarter speed, while requested gait cycle counts take four times longer. Home/Stand duration and explicit wait seconds stay unchanged. Existing physical installations retain any explicit speed scale. Firmware-stored servo angle limits are separate from software bounds and must also permit the intended targets; a rejected servo command can fault and disarm the runtime.


### Outward-reference correction (v2)

The physical photographs and CAD-mesh audit establish a locally outward reference: front legs point robot-forward at center, rear legs point robot-rearward. Update the Deck application first, then use Update Pi to install the **outward 120 reference** gait versions and matching profile. This preserves the Pi's actual direction settings and center trims; it does not repeat earlier reversal patches. The globally-forward v1 conversions are archived, not loaded alongside the corrected gaits. Stand keeps its existing pose, waits for its five-second movement to finish before accepting joystick motion, and resets phase. Leg transitions use coordinated foot-space targets with joint-rate bounds.

All three active gaits were checked at 1,000 samples in the CAD model, including mirrored rear references and passive-foot stops. The measured extra commanded depth during entry was removed. This is a geometric audit, not dynamic or physical stability certification. See `docs/coordinate-convention.md` and `artifacts/physical_pose_audit/metrics.json` for scope and figures. Support the robot when updating because its service is stopped and restarted disarmed.

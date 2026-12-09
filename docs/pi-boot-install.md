# Pi installation and automatic startup

This installer boots directly into normal hardware robot-control mode. It does not launch motor setup, arm, Home, or play a gait automatically. The robot is ready for explicit Deck commands after the USB adapter and powered servos respond. The system service runs without an SSH session or an interactive login.

The owner confirmed that the motors are working and centered. On installation, `calibrated` is set to `true` based on that confirmation; the installer does not measure calibration or reprogram motors. Existing IDs, zero offsets, directions and joint limits are preserved. A fresh installation uses the CAD-clearance profile's logical IDs and 120 degree centers. The only required GPIO mapping is pump BCM14 and valve BCM15, both LOW-on.

## One-time SSH installation

On Raspberry Pi OS Lite 64-bit, run as your normal SSH user, **without putting sudo before bash**:

```bash
curl -fL https://raw.githubusercontent.com/maevebaksa/ME193/main/scripts/bootstrap-pi.sh -o /tmp/me193-install.sh
bash /tmp/me193-install.sh
```

The script asks for sudo only for OS packages, groups, serial settings and service installation. It downloads a small working checkout under `~/ME193`, excluding the large simulation archives. Existing checkouts are updated only by a fast-forward on `main`, with tracked edits protected. Local private calibration files and the pairing token are retained; changed local configurations are backed up.

The installer installs robot-only Python dependencies, reserves GPIO14/15 by disabling the header UART/serial console, leaves Bluetooth available for BLE scanning, and enables `me193-robot.service` for boot. If UART settings changed, it defers hardware startup until reboot:

Serial configuration uses the separate noninteractive functions in [Raspberry Pi's raspi-config](https://github.com/RPi-Distro/raspi-config/blob/trixie/raspi-config).

```bash
sudo reboot
```

Reboot is not automatic. After reconnecting:

```bash
systemctl status me193-robot.service --no-pager
hostname -I
cat ~/.config/me193/environment
```

Use the Pi's Wi-Fi address, UDP port **19300**, and the displayed `ME193_TOKEN` value in the Deck's System page. Keep the token private. You can disconnect SSH once installation is complete.

If the checkout is already up to date, installation can also be run directly:

```bash
cd ~/ME193
bash scripts/install-pi.sh
```

Connect the USB servo adapter before installing so a unique `/dev/serial/by-id/` path can be selected for a fresh profile. Existing serial paths are preserved. If several adapters are connected, specify the intended `serial_port` in `configs/robot.local.json`. With no adapter discovered, a fresh profile retains `/dev/ttyUSB0`; correct that field if your adapter appears elsewhere. The service retries startup every five seconds if the bus is unavailable. It does not run motors before receiving commands.

GPIO14/15 use physical header pins 8/10. Boot installation does not establish that a 5 V-referenced board input is electrically safe for Pi GPIO; retain the compatible interface described in [hardware wiring](hardware.md).

## Try the older gaits from the Deck

The installer uses the original `gaits/cad-clearance` library, with its unchanged command trajectories:

| Deck selection | Description |
|---|---|
| Four-leg trot - straight priority; extended arm | Original default fast trot, prioritizing straighter travel |
| Four-leg trot - speed priority; tucked arm; more drift | Original faster alternative with tucked arm |
| Hand-coded slow crawl - 60 mm / 0.4 Hz | Original hand-coded baseline |

On the Deck, update the ME193 checkout and launch:

```bash
cd ~/ME193
bash scripts/launch-robot-controller.sh --robot YOUR_PI_IP
```

This is the **live robot controller**, not a demo. It opens the matching v4 profile and the preserved old library. Enter your shared token in System. While disarmed, choose a gait and press **Upload & select**. Then **Arm → Home**, and play Forward cycles or use the hold-to-drive control. Home and Stand use the same symmetrical hardware standing reference described below; support the robot for the first test after changing its direction mapping or stance.

The two fast trots still reject turning commands because their turning tests failed. The older fast gaits are available for your physical trials, but they did not meet the newer estimated torque-reserve/tracking criteria. Their original behavior is retained rather than being silently slowed or rewritten. Model compatibility and configured joint limits remain enforced; a narrowed calibration may legitimately reject a gait.

The separate v5 timed-reference research library and old rigid-foot or unrestricted-foot models are not mixed into this installation. Selecting an incompatible model is not enabled by changing its label.

## Service controls

```bash
sudo systemctl restart me193-robot.service
sudo systemctl stop me193-robot.service
sudo systemctl start me193-robot.service
journalctl -u me193-robot.service -n 80 --no-pager
```

Stop/restart sends SIGINT so the runtime can switch outputs off and close the servo connection. Every process start is disarmed; a restart does not resume a previous motion. To turn off automatic startup:

```bash
sudo systemctl disable --now me193-robot.service
```

Updates never require replacing your private calibration with a new template. Rerunning the bootstrap stops the managed runtime before updating source. Unknown system services, custom service drop-ins, incompatible model profiles, or a separately running manual robot process are reported rather than overwritten or run concurrently.


### Repair an older service with quoted paths

If the journal reports `WorkingDirectory= path is not absolute` for a quoted `/home/...` path, the old installer quoted single-path directives incorrectly. On the Pi, remove only those wrapper quotes (keeping a backup), then reload and start the service:

```bash
sudo sed -i.bak -E '/^(WorkingDirectory|EnvironmentFile)=/s/="(.*)"$/=\1/' /etc/systemd/system/me193-robot.service
sudo systemctl daemon-reload
sudo systemctl restart me193-robot.service
systemctl status me193-robot.service --no-pager -l
```

This preserves the existing token and calibration. The corrected installer writes unquoted single-path values for both directives; `ExecStart` arguments and `Environment` assignments retain their own quoting rules. If the unit still fails, inspect `journalctl -u me193-robot -n 50 --no-pager` for the next startup error. SSH login alone does not imply that the robot UDP service is running.


For the physical v4 robot, **Home** and **Stand** now command the same hardware standing reference over five seconds: all hips -25 degrees and all knees +20 degrees relative to their calibrated centers, using each motor's saved direction. Arms return to their calibrated centers. This uses the owner's reported correctly oriented RL leg as an approximate reference, not CAD assembly offsets or a sampled walking phase. It preserves trims and joint limits. Symmetry is in direction-corrected joint offsets; raw servo readings can differ. This is an unverified hardware pose, not proof of balance.

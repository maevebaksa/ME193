# Legacy browser controller

The default is now the [native Qt Python app](native-controller.md). This page documents the earlier browser interface.

Run from the project root with `python -m me193.controller --web`, then open <http://127.0.0.1:8080> in Chromium or Firefox. There are no controller Python dependencies beyond the standard library. The robot runtime can run on the same computer in dry-run mode first. For the Pi, enter its Wi-Fi hostname/IP, UDP port 19300, and matching `ME193_TOKEN` in System. Tokens remain in process/browser memory and are not written to saved paths.

The layout follows the ME134 controller's dark teal surfaces, mint actions, rounded panels, tabs, and persistent stop control, based on <https://github.com/maevebaksa/ME134-Code/blob/main/tools/deck.html>.

## Controls

- **Drive:** deliberately arm, upload/select a gait, then hold **LB** while moving the left stick for forward/turn and the right stick for arm control. **A** grabs, **X** releases, and **B** latches emergency stop. The keyboard Space key also stops when outside form inputs. Touch pads work while holding the enable button with another finger.
- **Paths:** add movements and cycles, reorder using arrows, save named paths locally, or import/export JSON. Wait uses seconds. Grab/release ignores cycle count. Run transmits the entire sequence; cancel disarms the robot. Movement cycles are not measured travel distances or angles.
- **Dance** on outward120. For inverted Dance, select **26 Inverted wide D** while disarmed and support the robot upside down. For upright Dance, select an upright gait. Arm in Drive. Open Dance, choose **Dance stance** and wait five seconds for **Ready**. Hold L1 or the on-screen button. Rock the left stick sideways to shimmy or forward and back to bow. Pull the right stick down to kneel or push it up to rise. Combine the sticks to lean while crouching. Center both while holding to return to level. Release to hold the current pose.
- **System:** connection, gait downloads, pump/valve, motor assignment wizard, calibrated servo diagnostics, activity log, and E-stop reset.

In Steam Deck Desktop Mode add the browser as a non-Steam game, use Steam Input's **Gamepad** layout, and open the local URL. Steam + X opens the on-screen keyboard. The Gamepad API needs a focused page and may need an initial button press. Keep the page focused during automated paths: losing focus or hiding the page stops manual motion and stops heartbeats; the robot watchdog disarms. A canceled or lost UDP acknowledgement is shown as an error, not success.

## Motor assignment

Run the Pi runtime with `--hardware --setup` as described in hardware.md. In System, scan motor IDs, select one, and use **Identify (+3° nudge)** with the mechanism supported. Assign each hip/knee to FL, FR, BL or BR; assign the remaining two motors to the arm. BL/BR map to internal rl/rr names. Set measured servo neutral degrees, direction and conservative mechanical limits in radians. Repeat all ten assignments, confirm calibration, complete setup, then restart the Pi in its ordinary hardware mode. No automatic identification movement occurs merely from scanning. The end gripper uses the pneumatic outputs.

## Updates and files

Local gait files are read from `gaits/`; `--gaits` changes this. GitHub release downloads validate hashes and model IDs using `me193.updates.download_gaits`. The default repository is `maevebaksa/ME193`. Releases must include `manifest.json` and `gaits.json`. Opt-in polling downloads every ten minutes; it never activates a gait. Upload and select while disarmed. Application source updates are handled by the project updater scripts, separately from data-only gait downloads.

Saved paths live in browser localStorage on this Deck. Export paths for backups or another browser profile. The server binds only to localhost, requires a custom request header, and rejects foreign Origins. It uses no public CDN assets. Run only one browser controller for a robot at a time.

## Transport and tests

UDP commands have unique IDs and monotonically increasing sequence values. Retries preserve both values, permitting the robot to deduplicate. Replies must match the current ID and protocol version and arrive from the configured endpoint. Commands are serialized so sequence values cannot arrive out of order; timeout retries are bounded. The browser emits a heartbeat every 200 ms while focused. Manual controls have one in-flight update at most. Runtime watchdog and emergency stop remain authoritative.

Run `python -m unittest discover -s tests -p test_controller.py`. Tests use a real loopback UDP fake robot to verify ACK matching, idempotent retry envelopes, remote rejections, finite motion values and concurrent command ordering. Physical Steam Deck input, radio behavior and motor movement still need commissioning on the actual hardware.

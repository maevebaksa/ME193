# Releases, updates, and backups

The GitHub repository is the source backup. Software and gait data use separate update paths. No UDP command executes source code or Python received from the Deck.

## Corrected passive-foot release

**Release 0.6:** use `me193-cad-clearance-v4`, `configs/robot-cad-clearance.json` and `gaits/cad-clearance`. This model includes CAD-derived foot and knee restrictions. Version 0.5 corrected the feet but allowed upper/lower leg interference; its gait speeds are historical. The CAD launcher uses a separate v4 practice-calibration directory.

Each optimized trajectory may declare `metadata.target_slew_rad_s`. The robot uses that exact rate within its local `gait_slew_rad_s` ceiling, and rejects a gait requiring a higher ceiling. The v4 study uses a 5 rad/s ceiling while retaining the same nominal 6 V torque-speed model. Updating gait data does not silently raise an existing robot's ceiling. This field is not accepted on unslewed sinusoidal definitions.

Current releases exclude old v1/v2/v3 CAD gait bundles. Model mismatch rejection is intentional: do not relabel old trajectories to bypass it. The passive feet have no motor IDs; the existing ten logical servo IDs are unchanged. Preserve measured hardware calibration separately when commissioning the v4 profile; a gait download does not migrate calibration or rewrite joint limits.

Hardware startup rejects the known superseded CAD profiles, even if their old calibration flag is set. Their dry-run simulations remain available for historical reproduction. Setup mode remains available for commissioning and recovery; this does not rewrite calibration automatically.

The fast four-leg gait explicitly requires grippy material on every foot, including rear contact edges. Its pad requirement appears in the Drive status. Downloading gait data cannot change the physical pads. Existing hardware calibration is not silently overwritten; commission the corrected profile before hardware use.

Update both Pi and controller software to 0.6 when installing this gait channel. The fast choices declare `metadata.allow_turning=false` because their tested turn commands failed stability checks. Version 0.6 enforces this flag for manual and scripted turns, and the native Drive page shows it. A gait download alone cannot add enforcement to older runtime code. The slow baseline's turning results remain experimental, without a calibrated turn angle.

The release also includes `ME193-Milestone-9.zip`, `ME193-Milestone-10.zip` and the combined `ME193-assignment-assets.zip`, containing corrected physics only. Historical rigid-foot evidence remains labeled in the repository for reproducibility.

## Gait release

1. Run optimization and review its video, limits, model identity, and measurements.
2. Add the selected gait JSON to `gaits/` and commit it. Keep the model ID unchanged only when geometry, joint coordinates, and calibration semantics are compatible.
3. Run `python -m me193.updates gaits/*.json --output dist` (on Windows explicitly name the JSON paths).
4. Publish `dist/gaits.json` and `dist/manifest.json` as assets of a GitHub release. The bundled release workflow does this when a `v*` tag is pushed.
5. In the Deck Updates tab, check/download the latest release. The updater validates schema, finite values, path-safe names, SHA-256, and model ID before writing files.
6. With the robot disarmed, upload/select a gait. Its joint limits are checked again by the robot. Downloading alone never starts motion. The current CAD profile's Home/Startup commands apply the selected gait's initial leg and arm pose over three seconds when explicitly requested. Selection itself does not move a motor. Manual arm control remains available, and changing its pose can change walking performance.

The checksum detects corruption; it is not an independent signature. Trust depends on GitHub HTTPS and repository/release access. Never grant release write access to untrusted users. Public repository updates work without credentials. Private release downloads are not yet supported end-to-end (the API token can read metadata, but browser asset URLs still need access).

The updater uses `truststore` for operating-system certificate verification, including Windows certificate chains. HTTPS verification and hostname checks remain enabled. Install the project's dependencies rather than disabling certificate checks if an older standalone Python environment cannot verify GitHub.

## Software automatic updates

Clone the trusted repository into `~/ME193`, then install the optional user timer:

```sh
mkdir -p ~/.config/systemd/user
cp scripts/me193-update.service scripts/me193-update.timer ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now me193-update.timer
```

It checks daily and only fast-forwards the current checkout to `origin/main`. It defers if the robot service/process is running or tracked files have edits. It never restarts a moving robot. Restart the controller after an update; install changed dependencies with `bash scripts/install.sh controller` or `robot`. Inspect update logs with `journalctl --user -u me193-update.service`. For a different install directory, edit `WorkingDirectory` and `ExecStart` first.

Keep physical calibration in `configs/robot.local.json` and use that configuration on the Pi. Local configuration, tokens, and generated environments are excluded from Git. Preserve a private backup of calibration separately. The tracked `configs/robot.json` is a provisional example.

## Recovery

Git retains earlier source/gait versions. Stop the robot, inspect `git log`, then check out a known good commit. Roll back a gait by downloading its old release or restoring its JSON from Git, then upload/select while disarmed. Do not silently mix a gait with a different robot model ID.
# CAD gait channel

Release manifests map model IDs to separate bundles. The original `gaits.json` remains compatible with the provisional demonstration; `me193-cad-clearance-v4-gaits.json` contains the current CAD controller choices. Checksums cover both. A CAD client downloads its matching bundle and the robot still validates the model ID, declared joint envelopes and full trajectory before accepting it.

The release workflow selects only top-level `gaits/cad-clearance/*.json` for the current CAD channel. Failed and superseded experiments stay in the artifact/history directories. Gait updates contain data only. Physical calibration is never replaced by a gait download.

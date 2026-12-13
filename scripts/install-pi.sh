#!/usr/bin/env bash
# Run as the Pi login user: bash scripts/install-pi.sh
# Only privileged OS operations use sudo. No gait is armed or played here.
set -euo pipefail
if ! command -v apt-get >/dev/null 2>&1; then
  echo 'This installer is for Raspberry Pi OS. On Steam Deck, run bash scripts/install-deck.sh instead.' >&2
  exit 2
fi
umask 077
if [[ ${EUID} -eq 0 ]]; then
  echo 'Run this script as your normal Pi user, without sudo.' >&2
  exit 2
fi
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
pi_user=$(id -un)
pi_home=$(getent passwd "$pi_user" | cut -d: -f6)
[[ -n "$pi_home" && -d "$pi_home" ]] || { echo 'Cannot determine your home directory.' >&2; exit 2; }
unit=/etc/systemd/system/me193-robot.service
marker='# Managed by ME193 scripts/install-pi.sh'
sudo -v

# Refuse to silently replace a hand-written system unit or its drop-ins.
existing=$(systemctl show me193-robot.service --property=FragmentPath --value 2>/dev/null || true)
if [[ -n "$existing" ]]; then
  if [[ "$existing" != "$unit" ]] || ! sudo grep -Fxq "$marker" "$existing"; then
    echo "Existing system service is not installer-owned: $existing" >&2
    echo 'Back it up and remove/rename that unit before using this installer.' >&2
    exit 2
  fi
fi
dropins=$(systemctl show me193-robot.service --property=DropInPaths --value 2>/dev/null || true)
[[ -z "$dropins" ]] || { echo "Existing service drop-ins need review: $dropins" >&2; exit 2; }

# Stop both forms before changing dependencies. The replacement uses SIGINT so
# asyncio cleanup turns pneumatic outputs off and releases servo torque.
if [[ -n "$existing" ]]; then sudo systemctl stop me193-robot.service; fi
if systemctl --user cat me193-robot.service >/dev/null 2>&1; then
  systemctl --user disable --now me193-robot.service
fi
if pgrep -u "$pi_user" -f '(^|[[:space:]])-m[[:space:]]+me193[.]robot([[:space:]]|$)' >/dev/null; then
  echo 'A manually launched me193.robot is still running. Stop that process before installing dependencies.' >&2
  exit 2
fi
sudo apt-get update
sudo apt-get install -y python3 python3-venv python3-dev build-essential swig git bluez raspi-config
for group in dialout gpio; do
  if ! getent group "$group" >/dev/null; then sudo groupadd --system "$group"; fi
  sudo usermod -aG "$group" "$pi_user"
done
# Reuse the repository's robot-only dependency installer; never install Qt or
# simulator/CAD packages on the Pi.
bash "$repo/scripts/install.sh" robot
temporary=$(mktemp)
trap 'rm -f -- "$temporary"' EXIT
"$repo/.venv/bin/python" "$repo/scripts/install_pi_config.py" \
  --repo "$repo" --home "$pi_home" --user "$pi_user" --unit-output "$temporary"

# GPIO14/15 must not also be serial-console/UART pins. These explicit nonint
# functions avoid the interactive do_serial flow in Raspberry Pi OS Bookworm.
# Source: RPi-Distro/raspi-config, bookworm, do_serial_cons/do_serial_hw.
# Do not disable Bluetooth, hciuart, or install disable-bt overlays: BLE stays on.
console_before=$(sudo raspi-config nonint get_serial_cons)
uart_before=$(sudo raspi-config nonint get_serial_hw)
sudo raspi-config nonint do_serial_cons 1
sudo raspi-config nonint do_serial_hw 1
[[ $(sudo raspi-config nonint get_serial_cons) == 1 && $(sudo raspi-config nonint get_serial_hw) == 1 ]] || {
  echo 'UART disable could not be verified; service was not started.' >&2; exit 1;
}
if [[ -f "$unit" ]]; then
  sudo cp -p -- "$unit" "$unit.backup-$(date +%Y%m%dT%H%M%S)-$$"
fi
sudo install -m 0644 -- "$temporary" "$unit"
sudo systemctl daemon-reload
sudo systemctl enable me193-robot.service
sudo systemctl enable --now bluetooth.service

# A boot UART change does not immediately release live pins. In that case the
# enabled service starts on the user's next reboot; do not auto-reboot over SSH.
live_console=0
if grep -Eq 'console=(serial[01]|ttyAMA[0-9]+|ttyS[0-9]+),' /proc/cmdline; then live_console=1; fi
live_uart=0
if [[ -e /dev/serial0 ]]; then live_uart=1; fi
if [[ "$console_before" != 1 || "$uart_before" != 1 || $live_console -eq 1 || $live_uart -eq 1 ]]; then
  echo 'Installed and enabled for boot. Reboot the Pi to release GPIO14/15 before hardware startup.'
  echo 'No automatic reboot was performed. After reboot: systemctl status me193-robot.service'
else
  sudo systemctl start me193-robot.service
  if systemctl is-active --quiet me193-robot.service; then
    echo 'Hardware service is active, in NORMAL mode and disarmed; it will start at boot.'
  else
    echo 'Service is enabled but not active yet. Check USB/servo power and: journalctl -u me193-robot.service -n 50' >&2
  fi
fi
echo "Shared token file (not printed): $pi_home/.config/me193/environment"
echo "Local calibration: $repo/configs/robot.local.json"
echo 'BLE remains enabled. No setup wizard, automatic arm, or movement was requested.'
sudo bash "$repo/scripts/install-wifi.sh"

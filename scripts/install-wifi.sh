#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
command -v nmcli >/dev/null
systemctl is-active --quiet NetworkManager
if [[ ! -x /usr/sbin/dnsmasq ]] || ! command -v iw >/dev/null; then
  apt-get install -y dnsmasq-base iw
fi
install -Dm644 pi_wifi.py /usr/local/lib/me193-wifi.py
install -Dm644 me193-wifi.service /etc/systemd/system/me193-wifi.service
systemctl daemon-reload
systemctl enable me193-wifi.service
systemctl restart me193-wifi.service

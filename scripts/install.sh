#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
role="${1:-controller}"
python3 -m venv .venv
case "$role" in
  controller) .venv/bin/python -m pip install -e '.[controller]' ;;
  robot) .venv/bin/python -m pip install -e '.[robot]' ;;
  sim) .venv/bin/python -m pip install -e '.[sim,dev]' ;;
  *) echo 'Usage: scripts/install.sh controller|robot|sim'; exit 2 ;;
esac
echo "Installed $role. See README.md for launch commands."

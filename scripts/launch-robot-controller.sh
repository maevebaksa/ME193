#!/usr/bin/env bash
# Live Deck controller using the preserved, older CAD-clearance gait library.
set -euo pipefail
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_dir"
if [[ ! -x .venv/bin/python ]]; then
  echo 'Install the controller first: bash scripts/install.sh controller' >&2
  exit 1
fi
exec .venv/bin/python -m me193.controller --fullscreen \
  --config configs/robot-cad-clearance.json --gaits gaits/cad-clearance \
  --state-dir "${XDG_CONFIG_HOME:-$HOME/.config}/me193-hardware" "$@"

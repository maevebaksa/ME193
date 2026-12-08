#!/usr/bin/env bash
set -euo pipefail
bundle_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_dir="${ME193_REPO:-$HOME/ME193}"
if [[ ! -x "$repo_dir/.venv/bin/python" ]]; then
  echo "Set ME193_REPO to your installed ME193 checkout (with .venv)." >&2
  exit 1
fi
cd "$repo_dir"
exec "$repo_dir/.venv/bin/python" -m me193.controller --demo --fullscreen \
  --config "$bundle_dir/robot-demo.json" --gaits "$bundle_dir/gaits" \
  --state-dir "$HOME/.config/me193-timed-6v-experiment"

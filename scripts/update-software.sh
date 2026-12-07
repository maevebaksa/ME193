#!/usr/bin/env bash
# Run from a trusted checkout. Never updates an active robot process.
set -euo pipefail
cd "$(dirname "$0")/.."
if systemctl --user is-active --quiet me193-robot.service 2>/dev/null || systemctl is-active --quiet me193-robot.service 2>/dev/null; then
  echo 'Robot service is running; software update deferred until it is stopped.'
  exit 0
fi
if pgrep -f '[p]ython.*-m me193.robot' >/dev/null; then
  echo 'Robot runtime is running outside systemd; software update deferred.'
  exit 0
fi
if [[ -n "$(git status --porcelain --untracked-files=no)" ]]; then
  echo 'Tracked files have local edits; update deferred to preserve them.'
  exit 0
fi
git fetch origin main
git merge --ff-only origin/main
echo 'Source updated. Restart the controller to load changes. Optional dependency changes require rerunning install.'

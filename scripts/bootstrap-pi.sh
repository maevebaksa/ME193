#!/usr/bin/env bash
# Download with curl, then run as the normal Pi login user (not sudo).
set -euo pipefail
if ! command -v apt-get >/dev/null 2>&1; then
  echo 'This is the Raspberry Pi OS installer, not the Steam Deck installer.' >&2
  echo 'On the Deck, use scripts/bootstrap-deck.sh instead. No system changes were made.' >&2
  exit 1
fi
if [[ "$(uname -s)" != Linux || "$EUID" -eq 0 ]]; then
  echo 'Run this on Raspberry Pi OS as your regular SSH user, without sudo.' >&2
  exit 1
fi
repo_dir="${ME193_REPO:-$HOME/ME193}"
sudo apt-get update
sudo apt-get install -y git ca-certificates
if [[ -d "$repo_dir/.git" ]]; then
  origin="$(git -C "$repo_dir" remote get-url origin)"
  case "$origin" in
    https://github.com/maevebaksa/ME193|https://github.com/maevebaksa/ME193.git|git@github.com:maevebaksa/ME193.git) ;;
    *) echo "Refusing to update an unrelated repository at $repo_dir" >&2; exit 1 ;;
  esac
  if [[ "$(git -C "$repo_dir" branch --show-current)" != main ]]; then
    echo 'Existing checkout is not on main. Preserve your branch before using the automatic installer.' >&2
    exit 1
  fi
  if [[ -n "$(git -C "$repo_dir" status --porcelain --untracked-files=no)" ]]; then
    echo 'Tracked files have local edits. Preserve those edits before updating; local robot.local.json is kept.' >&2
    exit 1
  fi
  # Do not change runtime code under a live service.
  if sudo systemctl is-active --quiet me193-robot.service; then
    sudo systemctl stop me193-robot.service
  fi
  if systemctl --user is-active --quiet me193-robot.service 2>/dev/null; then
    systemctl --user stop me193-robot.service
  fi
  if pgrep -f '[p]ython.*-m me193.robot' >/dev/null; then
    echo 'Stop the manually launched robot runtime before updating.' >&2
    exit 1
  fi
  git -C "$repo_dir" fetch origin main
  git -C "$repo_dir" merge --ff-only origin/main
else
  if [[ -e "$repo_dir" ]]; then
    echo "Destination exists but is not a Git checkout: $repo_dir" >&2
    exit 1
  fi
  git clone --depth 1 --filter=blob:none --sparse https://github.com/maevebaksa/ME193.git "$repo_dir"
  git -C "$repo_dir" sparse-checkout set me193 scripts configs gaits docs
fi
exec bash "$repo_dir/scripts/install-pi.sh" "$@"

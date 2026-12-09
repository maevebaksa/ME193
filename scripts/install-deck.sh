#!/usr/bin/env bash
# Install the native controller entirely inside the normal user's home directory.
set -euo pipefail
umask 077
fail() { printf 'ME193: %s\n' "$*" >&2; exit 1; }
[[ "$(uname -s)" == Linux && "$(uname -m)" == x86_64 ]] || fail 'Run this installer on the Steam Deck (Linux x86_64).'
[[ "$EUID" -ne 0 ]] || fail 'Run as your normal Steam Deck user, without sudo.'
for tool in git curl realpath pgrep mktemp; do
  command -v "$tool" >/dev/null 2>&1 || fail "Required command is missing: $tool. Use SteamOS Desktop Mode."
done
[[ -n "${HOME:-}" && -d "$HOME" ]] || fail 'Your home directory is unavailable.'
deck_home=$(realpath -- "$HOME")
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
case "$repo/" in "$deck_home/"*) ;; *) fail 'The checkout must be inside your home directory.' ;; esac
[[ -f "$repo/pyproject.toml" && -f "$repo/scripts/install_deck_shortcuts.py" ]] || fail 'This checkout is incomplete; run bootstrap-deck.sh again.'
if pgrep -f '(^|[[:space:]/])me193[./](controller|robot)([[:space:]/.]|$)' >/dev/null; then
  fail 'Close the ME193 controller and stop any robot runtime before installing or updating.'
fi
# Do not change SteamOS packages, its read-only image, or the user's shell profiles.
tools_dir="$deck_home/.local/share/me193-tools"
venv="$repo/.venv-deck"
for path in "$tools_dir" "$venv" "$deck_home/.cache/me193-uv"; do
  resolved=$(realpath -m -- "$path")
  case "$resolved/" in "$deck_home/"*) ;; *) fail "Path resolves outside your home: $path" ;; esac
done
[[ ! -L "$venv" ]] || fail 'The .venv-deck environment must not be a symbolic link.'
mkdir -p -- "$tools_dir"
uv="$tools_dir/uv"
if [[ ! -x "$uv" ]]; then
  installer=$(mktemp "$tools_dir/uv-installer.XXXXXX")
  trap 'rm -f -- "$installer"' EXIT
  curl --fail --show-error --location --proto '=https' --tlsv1.2 --retry 3 \
    https://astral.sh/uv/install.sh --output "$installer"
  UV_UNMANAGED_INSTALL="$tools_dir" sh "$installer"
  [[ -x "$uv" ]] || fail 'The uv installer did not create the expected executable.'
  rm -f -- "$installer"
  trap - EXIT
fi
export UV_PYTHON_INSTALL_DIR="$tools_dir/python"
export UV_CACHE_DIR="$deck_home/.cache/me193-uv"
# Use one Python-selection mechanism; uv rejects preference plus managed flags.
# Clear inherited selectors too, so a user's shell cannot recreate the conflict.
unset UV_PYTHON_PREFERENCE UV_MANAGED_PYTHON UV_NO_MANAGED_PYTHON
"$uv" python install --no-bin 3.12
if [[ -e "$venv" ]]; then
  [[ -f "$venv/pyvenv.cfg" && -x "$venv/bin/python" ]] || fail 'Existing .venv-deck is not a usable environment; it was left untouched.'
  "$venv/bin/python" -c 'import sys; assert sys.version_info[:2] == (3, 12), "Existing .venv-deck must use Python 3.12; it has not been replaced"'
else
  "$uv" venv --python 3.12 --managed-python "$venv"
fi
cd -- "$repo"
"$uv" pip install --python "$venv/bin/python" -e '.[controller]'
if ! PYGAME_HIDE_SUPPORT_PROMPT=1 "$venv/bin/python" -c 'from PySide6 import QtWidgets; import pygame'; then
  fail 'Qt or SDL could not load. Run in SteamOS Desktop Mode and check the missing-library message above. No system packages or read-only settings were changed.'
fi
"$venv/bin/python" "$repo/scripts/install_deck_shortcuts.py" --repo "$repo" --home "$deck_home"
printf '\nME193 is installed. Open the Desktop application menu > Games > ME193 Robot.\n'
printf 'For Gaming Mode, open Steam > Games > Add a Non-Steam Game to My Library,\n'
printf 'select ME193 Robot, and choose Add Selected Programs. This is a one-time Steam step.\n'
printf 'Steam instructions: https://help.steampowered.com/en/faqs/view/671A-4453-E8D2-323C\n'
printf 'This installer does not modify Steam shortcut databases or controller bindings.\n'

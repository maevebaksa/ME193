#!/usr/bin/env bash
# Public-repository bootstrap for Steam Deck. Run as the normal user in Desktop Mode.
set -euo pipefail
umask 077
fail() { printf 'ME193: %s\n' "$*" >&2; exit 1; }
[[ "$(uname -s)" == Linux && "$(uname -m)" == x86_64 ]] || fail 'Run this on the Steam Deck (Linux x86_64).'
[[ "$EUID" -ne 0 ]] || fail 'Run as your normal Steam Deck user, without sudo.'
[[ "$#" -le 1 ]] || fail 'Usage: bash bootstrap-deck.sh [checkout-directory]'
for tool in git curl realpath pgrep; do
  command -v "$tool" >/dev/null 2>&1 || fail "Required command is missing: $tool. Use SteamOS Desktop Mode."
done
[[ -n "${HOME:-}" && -d "$HOME" ]] || fail 'Your home directory is unavailable.'
deck_home=$(realpath -- "$HOME")
repo_dir=$(realpath -m -- "${1:-${ME193_REPO:-$deck_home/ME193}}")
case "$repo_dir/" in "$deck_home/"*) ;; *) fail 'Choose a checkout directory inside your home directory.' ;; esac
[[ "$repo_dir" != "$deck_home" ]] || fail 'Use a project subdirectory, not your home directory itself.'
if pgrep -f '(^|[[:space:]/])me193[./](controller|robot)([[:space:]/.]|$)' >/dev/null; then
  fail 'Close the ME193 controller and stop any robot runtime before updating.'
fi
if [[ -d "$repo_dir/.git" ]]; then
  origin=$(git -C "$repo_dir" remote get-url origin)
  case "$origin" in
    https://github.com/maevebaksa/ME193|https://github.com/maevebaksa/ME193.git|git@github.com:maevebaksa/ME193.git) ;;
    *) fail "Refusing to update an unrelated repository at $repo_dir" ;;
  esac
  [[ "$(git -C "$repo_dir" branch --show-current)" == main ]] || fail 'The existing checkout is not on main. Your branch has been left unchanged.'
  [[ -z "$(git -C "$repo_dir" status --porcelain)" ]] || fail 'The checkout has local changes or untracked files. Preserve them before updating.'
  git -C "$repo_dir" fetch origin main
  # Refuse local commits as well as conflicts; the bootstrap only follows upstream.
  git -C "$repo_dir" merge-base --is-ancestor HEAD origin/main || fail 'Local history differs from GitHub main; no merge or reset was performed.'
  git -C "$repo_dir" merge --ff-only origin/main
else
  [[ ! -e "$repo_dir" ]] || fail "Destination exists but is not a Git checkout: $repo_dir"
  git clone --branch main --depth 1 --filter=blob:none --sparse \
    https://github.com/maevebaksa/ME193.git "$repo_dir"
  git -C "$repo_dir" sparse-checkout set me193 scripts configs gaits docs
fi
exec bash "$repo_dir/scripts/install-deck.sh"

#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
exec .venv/bin/python -m me193.controller --demo --config configs/robot-cad.json --gaits gaits/cad --state-dir .local-cad-demo "$@"

"""Export separate, demo-only Deck libraries without touching production data."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from me193.shared import validate_gait
from me193.robot.runtime import RobotRuntime
from me193.robot.hardware import validate_config


def export_library(sources, destination):
    destination = Path(destination)
    archive = destination.with_suffix('.zip')
    if destination.exists() or archive.exists():
        raise ValueError('Choose a new destination; existing libraries are preserved')
    if not sources or set(sources) - {'forward', 'left', 'right'}:
        raise ValueError('Supply forward/left/right source gait files')
    config = json.loads((ROOT/'configs/robot-cad-clearance.json').read_text())
    gaits = {}
    provenance = {}
    for kind, source in sources.items():
        source = Path(source)
        gait = copy.deepcopy(validate_gait(json.loads(source.read_text())))
        if gait['model_id'] != 'me193-cad-mass-v5':
            raise ValueError('Expected a v5 research gait; never relabel incompatible models')
        if gait.get('metadata', {}).get('target_slew_rad_s') != 5:
            raise ValueError('Expected the tested 5 rad/s command ceiling')
        if 'trajectory' not in gait:
            raise ValueError('Expected a complete recorded trajectory')
        for frame in gait['trajectory']['frames']:
            for name, value in frame['positions'].items():
                joint = config['joints'][name]
                if not joint['min_rad'] <= value <= joint['max_rad']:
                    raise ValueError('Trajectory exceeds preserved CAD coordinate limits')
        gait['id'] = 'timed-6v-experiment-' + kind
        gait['name'] = 'EXPERIMENT: ' + {'forward':'Walk', 'left':'Turn LEFT (play Forward)', 'right':'Turn RIGHT (play Forward)'}[kind]
        gait.setdefault('metadata', {}).update(research_only=True, allow_turning=False,
            experiment_playback_command='forward', hardware_qualified=False)
        gaits[kind] = validate_gait(gait)
        provenance[kind] = dict(source=str(source), source_sha256=hashlib.sha256(source.read_bytes()).hexdigest())
    config.update(model_id='me193-cad-mass-v5', calibrated=False,
        default_gait=gaits.get('forward', next(iter(gaits.values())))['id'],
        calibration_note='Separate research/demo profile. No measured calibration is included. Do not overwrite the existing robot.local.json. Timed servo behavior remains an unmeasured model assumption.')
    # Constructor uses DryRunHardware by default; validate exactly what the
    # existing controller's owned local runtime will accept, without any I/O.
    validate_config(config)
    RobotRuntime(config, list(gaits.values()))
    destination.mkdir(parents=True)
    (destination/'gaits').mkdir()
    for kind, gait in gaits.items():
        (destination/'gaits'/f'{gait["id"]}.json').write_text(json.dumps(gait, indent=2)+'\n')
    (destination/'robot-demo.json').write_text(json.dumps(config, indent=2)+'\n')
    launcher = '''#!/usr/bin/env bash
set -euo pipefail
bundle_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_dir="${ME193_REPO:-$HOME/ME193}"
if [[ ! -x "$repo_dir/.venv/bin/python" ]]; then
  echo "Set ME193_REPO to your installed ME193 checkout (with .venv)." >&2
  exit 1
fi
cd "$repo_dir"
exec "$repo_dir/.venv/bin/python" -m me193.controller --demo --fullscreen \\
  --config "$bundle_dir/robot-demo.json" --gaits "$bundle_dir/gaits" \\
  --state-dir "$HOME/.config/me193-timed-6v-experiment"
'''
    (destination/'launch-demo.sh').write_text(launcher, newline='\n')
    (destination/'README.txt').write_text('''ME193: separate 6 V timed-command experiment

This package contains gait DATA, not a replacement controller. Requires your
existing ME193 Python installation. It preserves the old gait folder/config.

Steam Deck Desktop Mode:
1. Extract this entire folder, for example ~/Downloads/ME193-timed-6v.
2. Open Konsole and run:
   bash ~/Downloads/ME193-timed-6v/launch-demo.sh
   If your checkout is elsewhere, prefix with ME193_REPO=/path/to/ME193.
3. On Drive, select an EXPERIMENT gait while disarmed; Upload & select.
4. Arm the local dry-run robot, use Home/Startup, then play Forward cycles.
   A LEFT/RIGHT gait already contains that turn; use Forward to replay it.
   Counts are cycles, not centimetres or degrees. Joystick turns are disabled.
5. Close this app and use your original launcher to return to the old system.

The demo displays commands/telemetry; it is not a live MuJoCo viewer. View the
milestone movies to see the physics simulation. The script always uses --demo
and connects to its own local simulated runtime, never the physical robot.

Manual library reload: System > Reload gait library. Path > Import imports
mission paths, not gait files. This experiment is not the normal latest-release
gait channel; leave automatic gait downloads off in this separate profile.

Hardware use requires a separately commissioned matching v5 profile on both
Deck and Pi, measured servo calibration and validation of loaded response.
Do not change a v5 gait's model_id to bypass the old v4 profile's rejection.
No calibrated profile or hardware-qualified gait is supplied here.
''')
    (destination/'provenance.json').write_text(json.dumps(provenance, indent=2)+'\n')
    manifest = {p.relative_to(destination).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in sorted(destination.rglob('*')) if p.is_file()}
    (destination/'checksums.json').write_text(json.dumps(manifest, indent=2)+'\n')
    with zipfile.ZipFile(archive, 'w', zipfile.ZIP_DEFLATED) as z:
        for p in sorted(destination.rglob('*')):
            if p.is_file():
                z.write(p, p.relative_to(destination.parent).as_posix())
    return archive


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for kind in ('forward', 'left', 'right'):
        parser.add_argument('--'+kind)
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    print(export_library({k:getattr(args,k) for k in ('forward','left','right') if getattr(args,k)}, args.out))


if __name__ == '__main__':
    main()

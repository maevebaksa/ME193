"""Private Pi configuration and systemd rendering; no hardware operations."""
import argparse
import json
import os
from pathlib import Path
import re
import secrets
import shutil
import time

MANAGED_MARKER = '# Managed by ME193 scripts/install-pi.sh'


def backup(path):
    path = Path(path)
    target = path.with_name(path.name + '.backup-' + str(time.time_ns()))
    shutil.copy2(path, target)
    os.chmod(target, 0o600)
    return target


def prepare_config(repo, config_path, serial_candidates=()):
    repo, path = Path(repo), Path(config_path)
    exists = path.exists()
    config = json.loads((path if exists else repo/'configs/robot-cad-clearance.json').read_text())
    if config.get('model_id') in {'me193-cad-v1', 'me193-cad-passive-v2', 'me193-cad-bracket-v3'}:
        raise ValueError('Existing profile is a retired CAD model; preserve its calibration and migrate deliberately to robot-cad-clearance. It was not relabeled.')
    # Readiness comes from the owner's explicit commissioning confirmation,
    # never from a measurement or movement performed by this installer.
    config['calibrated'] = True
    if not exists:
        # The owner explicitly confirmed centered, commissioned motors. Never
        # replace an existing mapping, zero, direction or limits.
        candidates = sorted(str(p) for p in serial_candidates)
        if len(candidates) == 1:
            config['serial_port'] = candidates[0]
        elif len(candidates) > 1:
            raise ValueError('Multiple USB serial adapters: create configs/robot.local.json with the intended serial_port first.')
    elif not config.get('serial_port'):
        candidates = sorted(str(p) for p in serial_candidates)
        if len(candidates) != 1:
            raise ValueError('Existing configuration needs a serial_port; no unique USB by-id adapter was found.')
        config['serial_port'] = candidates[0]
    config.setdefault('gpio', {}).update(pump=14, valve=15)
    if not isinstance(config.get('serial_port'), str) or not config['serial_port'].startswith('/dev/'):
        raise ValueError('serial_port must be an explicit /dev/ device path')
    if re.fullmatch(r'/dev/(?:serial[0-9]+|ttyAMA[0-9]+|ttyS[0-9]+)', config['serial_port']):
        raise ValueError('GPIO14/15 are pneumatic outputs; choose the USB servo adapter, not the GPIO UART.')
    # Fail before changing even the private file if its calibration/model cannot
    # run the selected library. DryRunHardware performs no serial/GPIO access.
    from me193.robot.hardware import validate_config
    from me193.robot.runtime import RobotRuntime
    validate_config(config)
    gait_paths = sorted((repo/'gaits/cad-clearance').glob('*.json'))
    if not gait_paths:
        raise ValueError('The cad-clearance gait library is missing or empty')
    gaits = [json.loads(p.read_text()) for p in gait_paths]
    RobotRuntime(config, gaits, token='installer-validation-only')
    if exists and json.loads(path.read_text()) == config:
        os.chmod(path, 0o600)
        return config
    if exists:
        backup(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp-' + secrets.token_hex(6))
    with temporary.open('x', encoding='utf-8') as handle:
        os.chmod(temporary, 0o600)
        handle.write(json.dumps(config, indent=2) + '\n')
    temporary.replace(path)
    return config


def ensure_environment(path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    os.chmod(path.parent, 0o700)
    if path.exists():
        contents = path.read_text()
        tokens = re.findall(r'^\s*ME193_TOKEN\s*=(.*)$', contents, re.MULTILINE)
        if tokens:
            if len(tokens) != 1 or not tokens[0].strip().strip('"\''):
                raise ValueError('Existing environment has an empty or duplicate ME193_TOKEN; repair it without replacing the shared secret.')
            os.chmod(path, 0o600)
            return False
        backup(path)
    else:
        contents = ''
    contents = contents.rstrip('\n') + ('\n' if contents else '')
    # Hex needs no shell/systemd escaping. Never print the shared secret.
    temporary = path.with_name(path.name + '.tmp-' + secrets.token_hex(6))
    with temporary.open('x', encoding='utf-8') as handle:
        os.chmod(temporary, 0o600)
        handle.write(contents + 'ME193_TOKEN=' + secrets.token_hex(32) + '\n')
    temporary.replace(path)
    return True


def unit_quote(value, exec_argument=False):
    value = str(value)
    if any(ord(c) < 32 for c in value):
        raise ValueError('Service paths cannot contain control characters')
    value = value.replace('\\', '\\\\').replace('"', '\\"').replace('%', '%%')
    if exec_argument:
        value = value.replace('$', '$$')
    return '"' + value + '"'


def unit_path(value):
    """WorkingDirectory/EnvironmentFile consume a raw path, not shell words.

    systemd's config_parse_working_directory and config_parse_unit_env_file
    expand specifiers but do not remove surrounding quotes or C escapes.
    """
    value = str(value)
    if any(ord(c) < 32 for c in value) or value != value.strip():
        raise ValueError('Service paths cannot contain control characters or surrounding whitespace')
    return value.replace('%', '%%')


def render_service(repo, home, user):
    if not re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_.-]*\$?', user) or user == 'root':
        raise ValueError('A non-root invoking account is required')
    repo, home = Path(repo), Path(home)
    args = [repo/'.venv/bin/python', '-m', 'me193.robot', '--hardware', '--config',
            repo/'configs/robot.local.json', '--gaits', repo/'gaits/cad-clearance']
    # systemd does not expand environment variables in the executable name.
    command = unit_quote(args[0]) + ' ' + ' '.join(unit_quote(a, True) for a in args[1:])
    return f'''{MANAGED_MARKER}
[Unit]
Description=ME193 hardware robot (starts disarmed)
Wants=network-online.target bluetooth.service
After=network-online.target bluetooth.service
StartLimitIntervalSec=0

[Service]
Type=simple
User={user}
SupplementaryGroups=dialout gpio
WorkingDirectory={unit_path(repo)}
Environment={unit_quote('HOME=' + str(home))}
Environment=PYTHONUNBUFFERED=1
EnvironmentFile={unit_path(home/'.config/me193/environment')}
ExecStart={command}
Restart=on-failure
RestartSec=5
KillSignal=SIGINT
TimeoutStopSec=5
UMask=0077

[Install]
WantedBy=multi-user.target
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', required=True)
    parser.add_argument('--home', required=True)
    parser.add_argument('--user', required=True)
    parser.add_argument('--unit-output', required=True)
    args = parser.parse_args()
    repo, home = Path(args.repo).resolve(), Path(args.home).resolve()
    config = prepare_config(repo, repo/'configs/robot.local.json', Path('/dev/serial/by-id').glob('*'))
    ensure_environment(home/'.config/me193/environment')
    Path(args.unit_output).write_text(render_service(repo, home, args.user))
    print('Private configuration preserved; pump BCM14, valve BCM15. Serial:', config['serial_port'])


if __name__ == '__main__':
    main()

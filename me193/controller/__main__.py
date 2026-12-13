"""Native Python controller. Use --web only for the legacy browser interface."""
import argparse
import copy
import json
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys


def startup_connection(state_dir, host=None, port=None, token=''):
    """Restore pairing unless an explicit endpoint selects a different robot."""
    from .pairing import load_pairing
    saved = load_pairing(state_dir)
    selected_host = host if host is not None else saved.get('host', '127.0.0.1')
    selected_port = port if port is not None else saved.get('port', 19300)
    same_endpoint = selected_host == saved.get('host') and selected_port == saved.get('port')
    return selected_host, selected_port, token or (saved.get('token', '') if same_endpoint else '')


def write_demo_drive_config(config, path):
    """Keep center trims across demo restarts, only for an otherwise identical profile."""
    from me193.robot.hardware import validate_config
    updated = copy.deepcopy(config)
    if path.exists():
        previous = json.loads(path.read_text(encoding='utf-8'))
        original_shape = copy.deepcopy(config)
        previous_shape = copy.deepcopy(previous)
        for value in (original_shape, previous_shape):
            for joint in value.get('joints', {}).values():
                joint.pop('zero_deg', None)
        if original_shape == previous_shape:
            for name in updated['joints']:
                updated['joints'][name]['zero_deg'] = previous['joints'][name]['zero_deg']
    validate_config(updated)
    path.write_text(json.dumps(updated, indent=2), encoding='utf-8')


def main():
    if '--web' in sys.argv:
        sys.argv.remove('--web')
        from .server import main as web_main
        return web_main()
    parser = argparse.ArgumentParser(description='ME193 native Qt controller')
    parser.add_argument('--robot')
    parser.add_argument('--robot-port', type=int)
    parser.add_argument('--config', default='configs/robot.json')
    parser.add_argument('--gaits', default='gaits')
    parser.add_argument('--state-dir', default=str(Path.home()/'.config/me193'))
    parser.add_argument('--demo', action='store_true', help='Launch and own an isolated local dry-run robot')
    parser.add_argument('--setup', action='store_true', help='Use motor assignment mode with --demo')
    parser.add_argument('--fullscreen', action='store_true')
    args = parser.parse_args()
    if args.setup and not args.demo: parser.error('--setup is for --demo; start the real robot service with --setup separately')
    try:
        from PySide6.QtWidgets import QApplication
        from PySide6.QtCore import QTimer
        from .native_core import Backend
        from .native import MissionControl
    except ImportError as exc:
        raise SystemExit(f'Native UI dependency missing: {exc}\nInstall with: python -m pip install -e ".[controller]"')
    config_path = Path(args.config).resolve()
    config = json.loads(config_path.read_text(encoding='utf-8'))
    state_dir = Path(args.state_dir).resolve()
    state_dir.mkdir(parents=True, exist_ok=True)
    child, log = None, None
    token = os.environ.get('ME193_TOKEN', '')
    if not args.demo:
        args.robot, args.robot_port, token = startup_connection(state_dir,args.robot,args.robot_port,token)
        try: profile = json.loads((state_dir/'hardware-profile.json').read_text(encoding='utf-8'))
        except (OSError,ValueError): profile = {}
        if isinstance(profile,dict) and profile.get('host')==args.robot and profile.get('model_id') in ('me193-hardware-forward120-v1','me193-hardware-outward120-v2'):
            repo=Path(__file__).resolve().parents[2]
            config_path=repo/('configs/robot-forward120-v1.json' if profile['model_id']=='me193-hardware-forward120-v1' else 'configs/robot-forward120.json')
            config=json.loads(config_path.read_text(encoding='utf-8'))
            args.config=str(config_path);args.gaits=str(repo/('gaits/archive-forward120-global-x' if profile['model_id']=='me193-hardware-forward120-v1' else 'gaits/forward120'))

    if args.demo:
        setup_config_path = state_dir/'demo-robot.local.json'
        if not setup_config_path.exists(): setup_config_path.write_text(json.dumps(config, indent=2), encoding='utf-8')
        config_path = setup_config_path if args.setup else state_dir/'demo-drive.local.json'
        if not args.setup: write_demo_drive_config(config, config_path)
        config = json.loads(config_path.read_text(encoding='utf-8'))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
            reservation.bind(('127.0.0.1', 0)); args.robot_port = reservation.getsockname()[1]
        args.robot, token = '127.0.0.1', secrets.token_urlsafe(24)
        env = dict(os.environ, ME193_TOKEN=token)
        log = open(state_dir/'demo-robot.log', 'w', encoding='utf-8')
        command = [sys.executable, '-m', 'me193.robot', '--bind', args.robot, '--port', str(args.robot_port),
                   '--config', str(config_path), '--gaits', str(Path(args.gaits).resolve())]
        if args.setup: command.append('--setup')
        child = subprocess.Popen(command, env=env, stdout=log, stderr=log,
                                 creationflags=subprocess.CREATE_NO_WINDOW if os.name=='nt' else 0)
        config['_demo'] = True
    app = QApplication(sys.argv[:1])
    app.setApplicationName('ME193'); app.setOrganizationName('ME193')
    backend = Backend(args.robot, args.robot_port, token)
    if args.demo:
        base_command = [part for part in command if part != '--setup']
        def switch_demo(setup):
            nonlocal child
            child.terminate()
            try: child.wait(timeout=3)
            except subprocess.TimeoutExpired: child.kill(); child.wait(timeout=3)
            # Drive preview uses the unmodified provisional pose limits. Practice setup
            # calibration may deliberately narrow them and invalidate demonstration gaits.
            drive_config = state_dir/'demo-drive.local.json'
            if not setup:
                write_demo_drive_config(json.loads(Path(args.config).read_text(encoding='utf-8')), drive_config)
            launch = list(base_command)
            launch[launch.index('--config')+1] = str(setup_config_path if setup else drive_config)
            if setup: launch.append('--setup')
            child = subprocess.Popen(launch,env=env,stdout=log,stderr=log,
                                     creationflags=subprocess.CREATE_NO_WINDOW if os.name=='nt' else 0)
        backend.demo_mode_handler = switch_demo
    window = MissionControl(backend, config, Path(args.gaits).resolve(), config_dir=state_dir)
    if args.fullscreen: window.showFullScreen()
    else: window.show()
    def connect_saved():
        if not getattr(window, 'direct_ssid', ''):
            backend.connect_robot(args.robot, args.robot_port, token)
    if token:
        QTimer.singleShot(500, connect_saved)
    try: exit_code = app.exec()
    finally:
        backend.shutdown()
        if child:
            child.terminate()
            try: child.wait(timeout=3)
            except subprocess.TimeoutExpired: child.kill(); child.wait(timeout=3)
        if log: log.close()
    if exit_code == 42:
        os.execv(sys.executable, [sys.executable, '-m', 'me193.controller', *sys.argv[1:]])
    return exit_code


if __name__ == '__main__': sys.exit(main())

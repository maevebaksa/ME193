"""Create a home-local native controller launcher; never edit Steam's database."""
import argparse
import os
from pathlib import Path
import shlex


ICON = '''<svg xmlns="http://www.w3.org/2000/svg" width="256" height="256" viewBox="0 0 256 256">
<rect width="256" height="256" rx="54" fill="#0f1418"/>
<rect x="58" y="66" width="140" height="91" rx="25" fill="#98cbff"/>
<path d="M74 144 49 188 36 188 M100 148 87 211 73 211 M158 148 171 211 185 211 M183 144 207 188 220 188" fill="none" stroke="#98cbff" stroke-width="14" stroke-linecap="round" stroke-linejoin="round"/>
<circle cx="103" cy="103" r="10" fill="#0f1418"/><circle cx="153" cy="103" r="10" fill="#0f1418"/>
<path d="M110 132H146" stroke="#0f1418" stroke-width="7" stroke-linecap="round"/>
</svg>'''


def checked_path(value):
    value = str(value)
    if any(ord(c) < 32 for c in value):
        raise ValueError('Launcher paths cannot contain control characters')
    path = Path(value)
    if not path.is_absolute():
        raise ValueError('Launcher paths must be absolute')
    return path


def desktop_value(value):
    return str(value).replace('\\', '\\\\')


def desktop_exec(arguments):
    # Desktop Entry escaping is applied first on read, then Exec tokenization.
    # This is not a shell command; single-quote shell escaping is inappropriate.
    result = []
    for arg in arguments:
        text = str(arg).replace('%', '%%')
        for char in ('\\', '"', '`', '$'):
            text = text.replace(char, '\\' + char)
        result.append(desktop_value('"' + text + '"'))
    return ' '.join(result)


def install_shortcuts(repo, home):
    repo, home = checked_path(repo), checked_path(home)
    repo, home = repo.resolve(), home.resolve()
    if not repo.is_relative_to(home) or repo == home:
        raise ValueError('The checkout must be a project directory inside your home')
    python = repo/'.venv-deck/bin/python'
    if not python.is_file():
        raise ValueError('Install the Deck Python environment before creating the launcher')
    for relative in ('configs/robot-cad-clearance.json', 'gaits/cad-clearance'):
        if not (repo/relative).exists():
            raise ValueError('Missing controller profile/library: ' + relative)
    data = home/'.local/share/me193'
    applications = home/'.local/share/applications'
    launcher = data/'launch-robot.sh'
    icon = data/'me193-robot.svg'
    desktop = applications/'me193-robot.desktop'
    state = home/'.config/me193-hardware'
    for path in (data, applications, launcher, icon, desktop, state, state/'controller.log'):
        if not path.resolve().is_relative_to(home):
            raise ValueError('Launcher destination resolves outside your home: ' + str(path))
    for path in (launcher, icon, desktop, state/'controller.log'):
        if path.is_symlink():
            raise ValueError('Refusing to overwrite a linked launcher/log file: ' + str(path))
    command = [str(python), '-m', 'me193.controller', '--fullscreen',
               '--config', str(repo/'configs/robot-cad-clearance.json'),
               '--gaits', str(repo/'gaits/cad-clearance'), '--state-dir', str(state)]
    shell = ('#!/usr/bin/env bash\nset -euo pipefail\n'
             + 'cd -- ' + shlex.quote(str(repo)) + '\n'
             + 'mkdir -p -- ' + shlex.quote(str(state)) + '\n'
             + 'exec >>' + shlex.quote(str(state/'controller.log')) + ' 2>&1\n'
             + 'exec ' + shlex.join(command) + ' "$@"\n')
    entry = ('[Desktop Entry]\nType=Application\nVersion=1.0\n'
             'Name=ME193 Robot\nComment=Native robot controller with the original walking gaits\n'
             + 'Exec=' + desktop_exec(['/usr/bin/bash', launcher]) + '\n'
             + 'Icon=' + desktop_value(icon) + '\n'
             'Terminal=false\nCategories=Game;Utility;\nStartupNotify=false\n')
    data.mkdir(parents=True, exist_ok=True)
    applications.mkdir(parents=True, exist_ok=True)
    # Only these three ME193-owned artifacts are written. Keep preferences,
    # calibration, other app entries and Steam's shortcuts.vdf untouched.
    for path, content, mode in ((launcher, shell, 0o755), (icon, ICON, 0o644), (desktop, entry, 0o644)):
        path.write_text(content, encoding='utf-8', newline='\n')
        os.chmod(path, mode)
    return {'desktop': desktop, 'launcher': launcher, 'icon': icon}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', required=True)
    parser.add_argument('--home', required=True)
    args = parser.parse_args()
    result = install_shortcuts(args.repo, args.home)
    print('Installed application:', result['desktop'])
    print('In Steam Desktop: Games > Add a Non-Steam Game > ME193 Robot > Add Selected Programs.')
    print('Then Gaming Mode > Library > Non-Steam > ME193 Robot. Leave Proton compatibility OFF.')


if __name__ == '__main__':
    main()

"""Update the installed native controller without changing system packages."""
from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys


TRUSTED_ORIGINS = {
    'https://github.com/maevebaksa/ME193',
    'https://github.com/maevebaksa/ME193.git',
    'git@github.com:maevebaksa/ME193.git',
    'ssh://git@github.com/maevebaksa/ME193.git',
}


def _run(arguments, repo, *, timeout=60, check=True):
    env = dict(os.environ, GIT_TERMINAL_PROMPT='0', PIP_NO_INPUT='1')
    # An inherited uv selector must not change the explicitly chosen environment.
    for key in ('UV_PYTHON_PREFERENCE', 'UV_MANAGED_PYTHON', 'UV_NO_MANAGED_PYTHON'):
        env.pop(key, None)
    try:
        result = subprocess.run([str(arg) for arg in arguments], cwd=repo,
                                env=env, capture_output=True, text=True,
                                encoding='utf-8', errors='replace', timeout=timeout,
                                creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
    except subprocess.TimeoutExpired:
        raise RuntimeError('Update step timed out. Check your connection and try Update application again.') from None
    except OSError:
        raise RuntimeError('Could not start an update tool. Check that Git and the controller environment are installed.') from None
    if check and result.returncode:
        # Tool output can include URLs with credentials or private environment data.
        raise RuntimeError('Update step failed. No automatic restart was performed; retry Update application after checking your connection.')
    return result


def update_application(repo: Path, progress=lambda message: None):
    """Fast-forward trusted source, sync this environment, and validate imports.

    A failure deliberately leaves the checkout intact rather than resetting files.
    Retrying always syncs dependencies, including when source is already current.
    """
    repo = Path(repo).resolve()
    if sys.prefix == sys.base_prefix:
        raise RuntimeError('Application updates require the installed controller virtual environment.')
    if not (repo / 'pyproject.toml').is_file():
        raise RuntimeError('The installed controller checkout could not be found.')
    progress('Checking the installed application...')
    def git(*args, **kwargs):
        return _run(['git', '-c', 'gc.auto=0', '-c', 'maintenance.auto=false', *args], repo, **kwargs)
    root = git('rev-parse', '--show-toplevel').stdout.strip()
    if Path(root).resolve() != repo:
        raise RuntimeError('The application folder is not the repository root.')
    if git('remote', 'get-url', 'origin').stdout.strip() not in TRUSTED_ORIGINS:
        raise RuntimeError('Application updates require the official maevebaksa/ME193 repository.')
    if git('branch', '--show-current').stdout.strip() != 'main':
        raise RuntimeError('Application updates require the main branch. Your current branch was left unchanged.')
    if git('status', '--porcelain', '--untracked-files=no').stdout.strip():
        raise RuntimeError('Application files have local edits. They were preserved; the update was not started.')
    previous = git('rev-parse', 'HEAD').stdout.strip()
    progress('Downloading the latest application...')
    git('fetch', 'origin', 'main', timeout=180)
    latest = git('rev-parse', 'refs/remotes/origin/main').stdout.strip()
    if git('merge-base', '--is-ancestor', 'HEAD', latest, check=False).returncode:
        raise RuntimeError('The local history differs from GitHub. Your files were preserved; automatic update stopped.')
    progress('Installing application files...')
    git('merge', '--ff-only', latest, timeout=120)
    progress('Updating controller dependencies. This may take a few minutes...')
    uv = Path.home() / '.local/share/me193-tools/uv'
    package = str(repo) + '[controller]'
    if uv.is_file() and os.access(uv, os.X_OK):
        command = [uv, 'pip', 'install', '--python', sys.executable, '-e', package]
    else:
        command = [sys.executable, '-m', 'pip', 'install', '-e', package]
    _run(command, repo, timeout=600)
    progress('Checking the updated controller...')
    _run([sys.executable, '-c',
          'from PySide6 import QtWidgets; import pygame, paramiko; '
          'import me193.controller.native, me193.controller.native_core'], repo, timeout=60)
    if sys.platform.startswith('linux') and Path(sys.prefix).resolve() == (repo / '.venv-deck').resolve():
        progress('Refreshing the Games menu launcher...')
        _run([sys.executable, repo / 'scripts/install_deck_shortcuts.py',
              '--repo', repo, '--home', Path.home()], repo, timeout=30)
    progress('Update complete. Restarting the controller...')
    return {'updated': previous != latest, 'revision': latest}

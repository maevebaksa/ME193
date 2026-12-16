"""Fallback recovery tests independent of the controller UI."""
from types import SimpleNamespace
import pytest
from scripts import pi_wifi as pi


def test_active_hotspot_survives_empty_station_list(monkeypatch, tmp_path):
    """An idle AP or a momentary loss of association must not trigger a scan."""
    monkeypatch.setattr(pi, 'REQUEST', tmp_path / 'missing')
    monkeypatch.setattr(pi, 'credentials', lambda: {})
    monkeypatch.setattr(pi, 'load', lambda *a, **kw: None)
    commands = []
    def run(argv, **kwargs):
        commands.append(argv)
        if 'GENERAL.STATE' in argv:
            return SimpleNamespace(returncode=0, stdout='100 (connected)')
        if 'GENERAL.CONNECTION' in argv:
            return SimpleNamespace(returncode=0, stdout=pi.AP)
        return SimpleNamespace(returncode=0, stdout='')
    monkeypatch.setattr(pi.subprocess, 'run', run)
    now = 0
    def sleep(seconds):
        nonlocal now
        now += seconds
        if now > 600:
            raise SystemExit
    monkeypatch.setattr(pi.time, 'monotonic', lambda: now)
    monkeypatch.setattr(pi.time, 'sleep', sleep)
    with pytest.raises(SystemExit):
        pi.watch()
    assert commands and all('GENERAL.STATE' in cmd for cmd in commands), [
        cmd for cmd in commands if 'GENERAL.STATE' not in cmd][:5]


def test_manual_retry_still_falls_back_without_router(monkeypatch, tmp_path):
    request = tmp_path / 'join'
    request.write_text('{"retry":true}')
    monkeypatch.setattr(pi, 'REQUEST', request)
    monkeypatch.setattr(pi, 'credentials', lambda: {})
    monkeypatch.setattr(pi, 'load', lambda *a, **kw: None)
    monkeypatch.setattr(pi, 'connected', lambda: False)
    now = 0
    def sleep(seconds):
        nonlocal now
        now += seconds
        assert now <= 3 + pi.GRACE
    monkeypatch.setattr(pi.time, 'monotonic', lambda: now)
    monkeypatch.setattr(pi.time, 'sleep', sleep)
    actions = []
    monkeypatch.setattr(pi, 'leave_hotspot', lambda: actions.append(('leave', now)))
    def activate(name):
        actions.append((name, now))
        raise SystemExit
    monkeypatch.setattr(pi, 'activate', activate)
    with pytest.raises(SystemExit):
        pi.watch()
    assert not request.exists()
    assert actions == [('leave', 3), (pi.AP, 3 + pi.GRACE)]


def test_failed_rescan_does_not_abort_retry(monkeypatch):
    calls = []
    def nm(*args):
        calls.append(args)
        if args[0] == '-g':
            return pi.AP
        if args[:2] == ('device', 'wifi'):
            raise RuntimeError('scan failed')
    monkeypatch.setattr(pi, 'nm', nm)
    pi.leave_hotspot()
    assert ('device', 'set', pi.DEVICE, 'autoconnect', 'yes') in calls

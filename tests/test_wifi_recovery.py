"""Fallback recovery tests independent of the controller UI."""
from types import SimpleNamespace
import pytest
from scripts import pi_wifi as pi


@pytest.mark.parametrize('returncode,stdout,expected', [
    (0, '', True),
    (0, 'Station 00:11:22:33:44:55 (on wlan0)\n', False),
    (1, '', False),
])
def test_station_guard(monkeypatch, returncode, stdout, expected):
    monkeypatch.setattr(pi.subprocess, 'run', lambda *a, **kw:
                        SimpleNamespace(returncode=returncode, stdout=stdout))
    assert pi.hotspot_idle() is expected


def test_station_query_unavailable(monkeypatch):
    def unavailable(*a, **kw):
        raise FileNotFoundError
    monkeypatch.setattr(pi.subprocess, 'run', unavailable)
    assert not pi.hotspot_idle()


@pytest.mark.parametrize('active,idle,should_retry', [
    (pi.AP, True, True),
    (pi.AP, False, False),
    ('saved-router', True, False),
])
def test_retry_only_idle_hotspot(monkeypatch, tmp_path, active, idle, should_retry):
    monkeypatch.setattr(pi, 'REQUEST', tmp_path / 'missing')
    monkeypatch.setattr(pi, 'credentials', lambda: {})
    monkeypatch.setattr(pi, 'load', lambda *a, **kw: None)
    monkeypatch.setattr(pi, 'connected', lambda: True)
    monkeypatch.setattr(pi, 'hotspot_idle', lambda: idle)
    monkeypatch.setattr(pi, 'nm', lambda *a: active)
    times = iter([0, 59, 60, 61])
    monkeypatch.setattr(pi.time, 'monotonic', lambda: next(times))
    retries = []
    monkeypatch.setattr(pi, 'leave_hotspot', lambda: retries.append(True))
    sleeps = iter([None])
    def sleep(_):
        if next(sleeps, False) is False:
            raise SystemExit
    monkeypatch.setattr(pi.time, 'sleep', sleep)
    with pytest.raises(SystemExit):
        pi.watch()
    assert bool(retries) is should_retry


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

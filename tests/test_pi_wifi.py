import pytest

from scripts import pi_wifi as pi
from me193.controller.wifi import active_hotspot, DIRECT_IP
from test_native_controller import app, window, udp_robot, until


def test_local_connection_needs_no_internet(monkeypatch):
    def nm(*args):
        assert args == ('-g', 'GENERAL.STATE', 'device', 'show', 'wlan0')
        return '100 (connected)'
    monkeypatch.setattr(pi, 'nm', nm)
    assert pi.connected()


def test_each_boot_gives_saved_networks_time(monkeypatch, tmp_path):
    calls = []
    monkeypatch.setattr(pi, 'STATE', tmp_path)
    monkeypatch.setattr(pi, 'REQUEST', tmp_path / 'missing')
    monkeypatch.setattr(pi, 'load', lambda *a, **kw: calls.append(kw))
    monkeypatch.setattr(pi, 'connected', lambda: False)
    monkeypatch.setattr(pi.time, 'sleep', lambda _: None)
    for start in [0, 100]:
        times = iter([start, start + 24, start + 25])
        monkeypatch.setattr(pi.time, 'monotonic', lambda: next(times))
        def activate(name):
            assert name == pi.AP
            assert next(times, None) is None
            raise SystemExit
        monkeypatch.setattr(pi, 'activate', activate)
        with pytest.raises(SystemExit):
            pi.watch()
    assert calls[0] == calls[1]
    profile = pi.profile(pi.AP, **calls[0])
    assert 'autoconnect=false' in profile and 'method=shared' in profile
    assert 'address1=10.42.0.1/24' in profile and calls[0]['key'] not in profile


def test_failed_switch_returns_to_hotspot(monkeypatch, tmp_path):
    monkeypatch.setattr(pi, 'PROFILES', tmp_path)
    calls = []
    def nm(*args):
        calls.append(args)
        if args[0] == '-g':
            return pi.AP
        if args[:2] == ('connection', 'up') and args[3] != pi.AP:
            raise RuntimeError
    monkeypatch.setattr(pi, 'nm', nm)
    pi.join('Baksa Fi Robot', 'test password')
    assert calls[-1] == ('connection', 'up', 'id', pi.AP, 'ifname', 'wlan0')
    assert calls[-2][3].startswith('ME193-client-')
    assert 'test password' not in repr(calls)
    assert not any('modify' in call for call in calls)


@pytest.mark.parametrize('output, expected', [
    ('phy#0\n\tInterface wlan0\n\t\tssid ME193-01abcd\n\t\ttype managed', 'ME193-01abcd'),
    ('\t\tssid Baksa Fi Robot\n', ''),
    ('\tInterface wlan0\n\t\ttype managed', None),
    (':ME193-01abcd\n:Baksa Fi Robot', None),
    ('', None),
])
def test_only_active_wifi(output, expected):
    assert active_hotspot(output) == expected


def test_deck_restore(window):
    w, b = window
    b.network_changed = lambda: w.on_connected(False)
    w.ip.setText('robot.local')
    w.port.setValue(19301)
    w.token.setText('original')
    w.save('wifi.json', {'ssid':'ME193-01abcd'})
    w.save('pairing.json', {'host':'robot.local'})
    w.wifi_changed(active_hotspot(':Other\n*:ME193-01abcd\n'))
    assert b.calls[-1] == ('connect', (DIRECT_IP,19301,'original'))
    w.connect_robot()
    b.host, b.token = DIRECT_IP, 'temporary'
    w.on_completed('connect', {})
    assert w.load('pairing.json', {}) == {'host':'robot.local'}
    assert not (w.config_dir / 'native.json').exists()
    w.token.setText('temporary')
    w.wifi_changed(active_hotspot(':ME193-01abcd\n*:Baksa Fi Robot'))
    assert b.calls[-1] == ('connect', ('robot.local',19301,'original'))
    assert w.ip.text() == 'robot.local' and not w.ip.isReadOnly()


def test_wifi_dialog(window):
    w, b = window
    calls = []
    b.wifi_pi = lambda *args: calls.append(args) or True
    w.ssh_pair_dialog(wifi=True)
    w.ssh_user.setText('pi')
    w.ssh_password.setText('SSH only')
    w.start_ssh_pair('details')
    assert calls[-1][-1] == {}
    w.on_completed('wifi_pi', dict(queued=False, ssid='ME193-123456', key='secret123'))
    assert w.load('wifi.json', {}) == {'ssid':'ME193-123456'}
    w.wifi_name.setText('Baksa Fi Robot')
    w.wifi_key.setText('pass phrase')
    w.ssh_fetch.click()
    assert calls[-1][-1] == dict(ssid='Baksa Fi Robot', key='pass phrase')
    assert not w.wifi_key.text()


def test_direct_alias_uses_original_key(tmp_path):
    from me193.controller.pairing import save_pairing
    from me193.controller.pi_update import trust_direct_alias
    from types import SimpleNamespace
    class Keys(dict):
        def add(self, host, kind, key):
            self[host] = {kind:key}
    keys = Keys({'pi.local':{'ed25519':'pinned'}})
    save_pairing(tmp_path, 'pi.local', 19300, 'paired')
    trust_direct_alias(SimpleNamespace(get_host_keys=lambda:keys), tmp_path, 22)
    assert keys[DIRECT_IP] == keys['pi.local']


def test_new_network_saved_only_after_success(monkeypatch, tmp_path):
    monkeypatch.setattr(pi, 'PROFILES', tmp_path)
    calls = []
    monkeypatch.setattr(pi, 'nm', lambda *args: calls.append(args))
    pi.join('Baksa Fi Robot', 'pass phrase')
    assert calls[-2][:2] == ('connection','up')
    assert calls[-1][:2] == ('connection','modify')
    assert calls[-1][3:5] == ('connection.autoconnect','yes')


@pytest.mark.parametrize('ssid, attempts', [
    ('ME193-01abcd', 10), ('ME193-ffffff', 0), ('', 0),
])
def test_heartbeat_loss_on_same_network(window, ssid, attempts):
    w, b = window
    b.network_changed = lambda: w.on_connected(False)
    w.save('wifi.json', {'ssid': 'ME193-01abcd'})
    w.token.setText('paired')
    w.port.setValue(19301)
    w.wifi_changed(ssid)
    w.on_connected(True)
    w.wifi_changed(ssid)
    w.held, w.inhibit = True, False
    b.calls.clear()
    b.connected_changed.emit(False)
    b.failed.emit('heartbeat', 'No acknowledgement')
    assert not w.held and w.inhibit
    for _ in range(15):
        w.wifi_changed(ssid)
    assert b.calls == [('connect', (DIRECT_IP, 19301, 'paired'))] * attempts


def test_hotspot_recovery_disarms_over_udp(app, udp_robot, tmp_path, monkeypatch):
    import json
    from pathlib import Path
    from me193.controller import native
    from me193.controller.native_core import Backend

    runtime, port = udp_robot
    root = Path(__file__).resolve().parents[1]
    monkeypatch.setattr(native, 'DIRECT_IP', '127.0.0.1')
    backend = Backend()
    config = json.loads((root / 'configs/robot.json').read_text())
    w = native.MissionControl(backend, config, root / 'gaits', config_dir=tmp_path, preview=True)
    try:
        ssid = 'ME193-01abcd'
        w.save('wifi.json', {'ssid': ssid})
        w.token.setText('native-test')
        w.port.setValue(port)
        w.wifi_changed(ssid)
        until(lambda: w.connected)
        w.wifi_changed(ssid)
        assert w.wifi_retries == 0
        assert backend.command('arm')
        until(lambda: runtime.armed)

        # Simulate a lost heartbeat, leaving the previous UDP session intact.
        def timeout(*args):
            raise TimeoutError('No acknowledgement')
        with monkeypatch.context() as loss:
            loss.setattr(backend.client, '_command', timeout)
            assert backend.command('heartbeat')
            until(lambda: not w.connected)
        w.wifi_changed(ssid)
        until(lambda: w.connected)
        w.wifi_changed(ssid)
        assert w.wifi_retries == 0
        assert not runtime.armed and not w.telemetry['armed']
    finally:
        w.close()
        w.deleteLater()
        app.processEvents()

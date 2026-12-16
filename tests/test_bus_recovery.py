"""Run the real LX16A packet driver against a simulated USB serial adapter."""
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from me193.robot.hardware import LX16Hardware
from me193.robot.runtime import RobotRuntime

ROOT = Path(__file__).resolve().parents[1]


class Port:
    def __init__(self, bus):
        self.bus = bus
        self.closed = self.failed = False

    def close(self):
        self.closed = True

    def reset_input_buffer(self):
        assert not self.closed
        if self.failed:
            raise OSError(5, 'Input/output error')

    def write(self, packet):
        self.reset_input_buffer()
        self.request = packet
        self.bus.writes.append(packet)
        return len(packet)

    def read(self, size):
        address, _, command = self.request[2:5]
        if not self.bus.power or address == self.bus.missing:
            return b''
        payload = {28: (500).to_bytes(2, 'little'), 21: bytes([0, 0, 232, 3])}
        data = bytes([85, 85, address, size - 3, command]) + payload.get(command, bytes(size - 6))
        return data + bytes([(~sum(data[2:])) & 255])


@pytest.fixture
def rig(monkeypatch):
    bus = SimpleNamespace(now=0., power=True, present=True, missing=None, ports=[], writes=[])
    def serial(port, **kwargs):
        assert port == '/dev/serial/by-id/robot'
        if not bus.present:
            raise FileNotFoundError(port)
        bus.ports.append(Port(bus))
        return bus.ports[-1]
    monkeypatch.setitem(sys.modules, 'serial', SimpleNamespace(Serial=serial))
    monkeypatch.setitem(sys.modules, 'gpiozero', SimpleNamespace(OutputDevice=Mock(side_effect=lambda *a, **kw: Mock())))
    spec = importlib.util.spec_from_file_location('lx16a', ROOT / 'lx16a.py')
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, 'lx16a', module)
    spec.loader.exec_module(module)
    config = json.loads((ROOT / 'configs/robot-forward120.json').read_text())
    config.update(calibrated=True, serial_port='/dev/serial/by-id/robot')
    hw = LX16Hardware(config)
    runtime = RobotRuntime(config, [], hardware=hw, clock=lambda: bus.now)
    yield runtime, hw, bus
    hw.close()
    assert all(port.closed for port in bus.ports)


def send(runtime, kind, seq, **payload):
    return runtime.receive(dict(version=1, id=str(seq), seq=seq, type=kind, payload=payload, token=''))


def finish_startup(runtime, hw):
    for _ in range(len(hw.config['joints'])):
        runtime.tick()
    assert hw.bus_ready and len(hw.servos) == 10
    assert not runtime.armed and not hw.armed


def test_usb_then_power_then_fresh_arm(rig):
    runtime, hw, bus = rig
    bus.present = False
    runtime.tick()
    assert not send(runtime, 'status', 1)['telemetry']['bus_ready']
    bus.present, bus.power = True, False
    bus.now = 1.99
    runtime.tick()
    assert not bus.ports
    bus.now = 2.
    runtime.tick()
    assert bus.ports[0].closed and not hw.bus_ready
    assert send(runtime, 'heartbeat', 2)['ok']
    denied = send(runtime, 'arm', 3)
    assert not denied['ok'] and 'power' in denied['error']
    bus.power, bus.now = True, 4.
    finish_startup(runtime, hw)
    assert not send(runtime, 'arm', 3)['ok']
    assert not any(p[4] in (1, 7, 11) or p[4:6] == bytes([31, 1]) for p in bus.writes)
    assert send(runtime, 'arm', 4)['ok']
    assert len([p for p in bus.writes if p[4:6] == bytes([31, 1])]) == 10


def test_partial_startup_is_discarded_and_estop_survives(rig):
    runtime, hw, bus = rig
    bus.missing = list(hw.config['joints'].values())[-1]['id']
    for _ in range(10):
        runtime.tick()
    assert not hw.bus_ready and not hw.servos and bus.ports[0].closed
    assert send(runtime, 'estop', 1)['ok']
    bus.now, bus.missing = 2., None
    finish_startup(runtime, hw)
    assert runtime.estop and not send(runtime, 'arm', 2)['ok']


def test_power_loss_before_arm_does_not_enable_any_torque(rig):
    runtime, hw, bus = rig
    finish_startup(runtime, hw)
    bus.power = False
    assert not send(runtime, 'arm', 1)['ok']
    assert not hw.bus_ready and not runtime.armed
    assert not any(p[4:6] == bytes([31, 1]) for p in bus.writes)
    bus.power = True
    finish_startup(runtime, hw)


@pytest.mark.parametrize('kind', ['arm', 'servo', 'disarm', 'servo_calibration_read'])
def test_stale_tty_recovers_without_service_restart(rig, kind):
    runtime, hw, bus = rig
    finish_startup(runtime, hw)
    previous = bus.ports[-1]
    if kind != 'arm':
        assert send(runtime, 'arm', 1)['ok']
        assert send(runtime, 'pump', 2, enabled=True)['ok']
    previous.failed = True
    result = send(runtime, kind, 3, joint='fl_hip', position_rad=0.)
    assert result['ok'] == (kind == 'disarm')
    assert previous.closed and not hw.bus_ready
    assert not any(hw.outputs.values()) and not runtime.armed
    bus.writes.clear()
    finish_startup(runtime, hw)
    assert bus.ports[-1] is not previous
    if runtime.tracking:
        assert runtime.tracking.port is bus.ports[-1]
    assert not any(p[4] == 1 or p[4:6] == bytes([31, 1]) for p in bus.writes)
    assert send(runtime, 'arm', 4)['ok']


def test_linux_hangup_during_buffer_reset(rig, monkeypatch):
    termios = pytest.importorskip('termios')
    runtime, hw, bus = rig
    finish_startup(runtime, hw)
    previous = bus.ports[-1]
    monkeypatch.setattr(previous, 'reset_input_buffer', Mock(side_effect=termios.error(5, 'Input/output error')))
    result = send(runtime, 'arm', 1)
    assert not result['ok'] and 'Reconnecting disarmed' in result['error']
    assert previous.closed and not hw.bus_ready
    finish_startup(runtime, hw)

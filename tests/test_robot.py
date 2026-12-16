import unittest
import tempfile
import json
import types
from pathlib import Path
from unittest.mock import patch
from me193.robot.runtime import RobotRuntime
from me193.robot.ble import parse_me134, parse_ibeacon
from me193.robot.hardware import validate_config, LX16Hardware, ReaddressUncertain


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.config = {'model_id': 'test', 'joints': {'hip': {'id': 1, 'zero_deg': 120, 'direction': 1, 'min_rad': -1, 'max_rad': 1}}, 'gripper': {'type': 'pneumatic'}}
        self.runtime = RobotRuntime(self.config, [], token='secret', clock=lambda: self.now)
        self.seq = 0

    def send(self, kind, payload=None, **extra):
        self.seq += 1
        packet = {'version': 1, 'id': str(self.seq), 'seq': self.seq, 'type': kind, 'payload': payload or {}, 'token': 'secret'}
        packet.update(extra)
        return self.runtime.receive(packet, ('127.0.0.1', self.seq))

    def test_arm_required_and_joint_limits(self):
        self.assertFalse(self.send('servo', {'joint': 'hip', 'position_rad': 0.1})['ok'])
        self.assertTrue(self.send('arm')['ok'])
        self.assertTrue(self.send('servo', {'joint': 'hip', 'position_rad': 0.1})['ok'])
        self.assertFalse(self.send('servo', {'joint': 'hip', 'position_rad': float('nan')})['ok'])
        self.assertFalse(self.send('servo', {'joint': 'hip', 'position_rad': 2})['ok'])
        self.assertEqual(self.runtime.hardware.positions['hip'], 0.1)

    def test_watchdog_clears_outputs_and_requires_rearm(self):
        self.send('arm')
        self.send('pump', {'enabled': True})
        self.now = 1
        self.runtime.tick()
        self.assertEqual(self.runtime.state, 'watchdog_timeout')
        self.assertFalse(self.runtime.hardware.outputs['pump'])
        self.assertFalse(self.runtime.armed)
        self.send('heartbeat')
        self.assertFalse(self.runtime.armed)

    def test_estop_latched(self):
        self.send('arm')
        self.send('estop')
        self.assertFalse(self.send('arm')['ok'])
        self.send('reset_estop')
        self.assertTrue(self.send('arm')['ok'])

    def test_auth_replay_and_ephemeral_ports(self):
        self.assertFalse(self.send('arm', token='wrong')['ok'])
        packet = {'version': 1, 'id': 'same', 'seq': 10, 'type': 'arm', 'payload': {}, 'token': 'secret'}
        a = self.runtime.receive(packet, ('host', 1))
        b = self.runtime.receive(packet, ('host', 2))
        self.assertEqual(a, b)
        self.assertTrue(a['ok'])
        packet.update(id='new', seq=9)
        self.assertFalse(self.runtime.receive(packet, ('host', 3))['ok'])
        packet.update(id='other', seq=11, type='manual')
        self.assertFalse(self.runtime.receive(packet, ('different-host', 3))['ok'])

    def test_stale_sequence_hint_is_authenticated_and_never_advances_watchdog(self):
        self.send('arm', seq=500)
        before = self.runtime.last_seen
        self.now = .6
        self.assertNotIn('last_seq', self.send('heartbeat', token='wrong'))
        denied = self.send('manual', {'forward':1})
        self.assertFalse(denied['ok'])
        self.assertEqual(denied['last_seq'], 500)
        self.assertEqual(self.runtime.last_seen, before)
        self.assertFalse(any(self.runtime.manual.values()))
        self.assertEqual(self.runtime.sequence['127.0.0.1'], 500)
        self.now = .8
        self.runtime.tick()
        self.assertFalse(self.runtime.armed)

    def test_script_validation_atomic(self):
        self.send('arm')
        self.assertFalse(self.send('script', {'steps': [{'command': 'forward', 'cycles': 2}, {'command': 'exec'}]})['ok'])
        self.assertEqual(self.runtime.steps, [])

    def test_setup_requires_detect_and_explicit_complete(self):
        self.runtime.setup = True
        self.assertFalse(self.send('arm')['ok'])
        self.assertFalse(self.send('setup_identify', {'id': 1})['ok'])
        self.assertTrue(self.send('setup_scan')['ok'])
        self.assertTrue(self.send('setup_identify', {'id': 1})['ok'])
        self.assertTrue(self.send('setup_assign', {'joint': 'hip', 'id': 1, 'zero_deg': 120, 'direction': 1, 'min_rad': -1, 'max_rad': 1})['ok'])
        self.assertFalse(self.send('setup_complete')['ok'])
        self.assertTrue(self.send('setup_complete', {'confirmed': True})['ok'])
        self.assertTrue(self.config['calibrated'])

    def test_ble_me134(self):
        self.assertEqual(parse_me134(b'FIS\x01\x04')['beacon_id'], 4)
        self.assertIsNone(parse_me134(b'FIS\x01\x00'))
        self.assertIsNone(parse_ibeacon(b'bad'))

    def test_malformed_commands_do_not_refresh_watchdog(self):
        self.send('arm')
        self.now = .6
        self.assertFalse(self.send('manual', {'forward': float('inf')})['ok'])
        self.send('status')
        self.now = .8
        self.runtime.tick()
        self.assertEqual(self.runtime.state, 'watchdog_timeout')

    def test_pneumatic_release_and_shutdown(self):
        self.config['scripts'] = {'shutdown': [{'command': 'disarm'}]}
        self.send('arm')
        self.send('grip', {'closed': True})
        self.assertEqual(self.runtime.hardware.outputs, {'pump': True, 'valve': True})
        self.send('grip', {'closed': False})
        self.assertEqual(self.runtime.hardware.outputs, {'pump': False, 'valve': False})
        self.send('shutdown')
        self.runtime.tick()
        self.assertFalse(self.runtime.armed)
        self.assertEqual(self.runtime.hardware.outputs, {'pump': False, 'valve': False})

    def test_home_zeros_but_startup_keeps_configured_pose(self):
        self.config['scripts'] = {key: [{'command': 'pose', 'positions': {'hip': .65}, 'duration_s': .2}] for key in ('home', 'startup')}
        self.send('arm')
        for kind, expected in (('home', 0.), ('startup', .65)):
            self.assertTrue(self.send(kind)['ok'])
            self.runtime.tick()
            self.assertEqual(self.runtime.hardware.positions['hip'], expected)

    def test_manual_pump_and_valve_order(self):
        self.send('arm')
        hw = self.runtime.hardware
        with patch.object(hw, 'output', wraps=hw.output) as write:
            self.send('pump', {'enabled': True})
            self.send('valve', {'enabled': False})
            self.assertEqual([c.args for c in write.call_args_list], [
                ('valve', True), ('pump', True), ('pump', False), ('valve', False)])

    def test_deck_pump_hold_top_up_and_release(self):
        self.assertFalse(self.send('grip_pump')['ok'])
        self.send('arm')
        hw = self.runtime.hardware
        with patch.object(hw, 'output', wraps=hw.output) as write:
            for i in range(40):
                self.now = i * .15
                self.assertTrue(self.send('grip_pump')['ok'])
                self.runtime.tick()
            self.assertEqual(write.call_count, 2)
            self.send('grip_hold')
            for _ in range(10):
                self.now += .5
                self.send('heartbeat')
                self.runtime.tick()
                self.assertEqual(hw.outputs, {'pump': False, 'valve': True})
            self.send('grip_pump')
            self.assertEqual(hw.outputs, {'pump': True, 'valve': True})
            self.send('grip', {'closed': False})
            self.send('grip_hold')
            self.assertEqual(hw.outputs, {'pump': False, 'valve': False})

    def test_missing_x_up_pauses_pump_then_watchdog_drops_valve(self):
        self.send('arm')
        self.send('grip_pump')
        self.now = .51
        self.send('heartbeat')
        self.runtime.tick()
        self.assertEqual(self.runtime.hardware.outputs, {'pump': False, 'valve': True})
        self.now = 1.5
        self.runtime.tick()
        self.assertEqual(self.runtime.hardware.outputs, {'pump': False, 'valve': False})

    def test_grab_holds_until_release_without_pulsing(self):
        self.send('arm')
        hw = self.runtime.hardware
        with patch.object(hw, 'output', wraps=hw.output) as write:
            self.send('grip', {'closed': True})
            for i in range(1, 121):
                self.now = i * .5
                self.send('heartbeat')
                self.runtime.tick()
                self.assertEqual(hw.outputs, {'pump': True, 'valve': True})
            self.send('grip', {'closed': False})
            self.assertEqual([c.args for c in write.call_args_list], [
                ('valve', True), ('pump', True), ('pump', False), ('valve', False)])

    def test_grab_stop_restores_manual_limits(self):
        for command, payload in [('estop', {}), ('disarm', {}), ('valve', {'enabled': False}),
                                 ('pump', {'enabled': False}), ('grip', {'closed': False})]:
            with self.subTest(command=command):
                self.send('arm')
                self.send('grip', {'closed': True})
                self.assertTrue(self.runtime.grip_active)
                self.send(command, payload)
                self.assertFalse(self.runtime.grip_active)
                self.assertEqual(self.runtime.hardware.outputs, {'pump': False, 'valve': False})
                if command == 'estop':
                    self.send('reset_estop')
                self.send('disarm')

    def test_valve_timeout_stops_manual_pump_even_after_repeated_on(self):
        self.config['valve_max_on_s'] = .3
        self.send('arm')
        self.send('pump', {'enabled': True})
        self.now = .2
        self.send('pump', {'enabled': True})
        self.now = .4
        self.runtime.tick()
        self.assertEqual(self.runtime.hardware.outputs, {'pump': False, 'valve': False})

    def test_pressure_outputs_have_bounded_pulse(self):
        self.config['pump_max_on_s'] = .3
        self.send('arm')
        self.send('pump', {'enabled': True})
        self.now = .4
        self.runtime.tick()
        self.assertEqual(self.runtime.hardware.outputs, {'pump': False, 'valve': False})
        self.assertTrue(self.runtime.armed)

    def test_physical_config_rejects_invalid_servo_mapping(self):
        self.config['gpio'] = {'pump': 17, 'valve': 27}
        validate_config(self.config)
        self.config['joints']['hip']['max_rad'] = 3
        with self.assertRaises(ValueError):
            validate_config(self.config)

    def test_loaded_gait_checks_limits(self):
        gait = {'schema_version': 1, 'id': 'test', 'name': 'test', 'model_id': 'test', 'frequency_hz': 1,
                'joints': {'hip': {'offset_rad': 0, 'amplitude_rad': 2, 'phase_rad': 0}}}
        with self.assertRaises(ValueError):
            RobotRuntime(self.config, [gait])

    def test_leg_gait_does_not_reset_arm(self):
        self.config['arm_joints'] = ['hip']
        gait = {'schema_version': 1, 'id': 'test', 'name': 'test', 'model_id': 'test', 'frequency_hz': 1,
                'joints': {'hip': {'offset_rad': 0, 'amplitude_rad': .2, 'phase_rad': 0}}}
        self.runtime.gaits['test'] = gait
        self.runtime.gait_id = 'test'
        self.send('arm')
        self.send('servo', {'joint': 'hip', 'position_rad': .4})
        self.send('manual', {'forward': 1})
        self.now = .1
        self.runtime.tick()
        self.assertEqual(self.runtime.hardware.positions['hip'], .4)

    def test_readdress_persists_and_dry_bus_stays_independent(self):
        self.runtime.setup = True
        with tempfile.TemporaryDirectory() as directory:
            self.runtime.config_path = Path(directory) / 'robot.json'
            self.send('setup_scan')
            self.send('setup_identify', {'id': 1, 'delta_deg': 2})
            self.assertEqual(self.runtime.last_identify['angle_deg'], 122)
            reply = self.send('setup_readdress', {'id': 1, 'new_id': 11})
            self.assertTrue(reply['ok'], reply)
            self.assertEqual(self.runtime.last_readdress['status'], 'verified')
            self.assertEqual(json.loads(self.runtime.config_path.read_text())['joints']['hip']['id'], 11)
            self.config['joints']['hip']['id'] = 52
            self.send('setup_scan')
            self.assertEqual(self.runtime.detected, [{'id': 11, 'angle_deg': 122}])

    def test_readdress_rejects_occupied_unscanned_id_and_estop(self):
        self.runtime.setup = True
        self.runtime.hardware.bus[90] = 120
        self.send('setup_scan')
        self.assertFalse(self.send('setup_readdress', {'id': 1, 'new_id': 90})['ok'])
        self.assertIn(1, self.runtime.hardware.bus)
        self.send('estop')
        self.assertFalse(self.send('setup_readdress', {'id': 1, 'new_id': 11})['ok'])
        self.assertFalse(self.send('setup_readdress', {'id': 1.5, 'new_id': 11})['ok'])

    def test_readdress_uncertainty_requires_rescan(self):
        self.runtime.setup = True
        self.send('setup_scan')
        with patch.object(self.runtime.hardware, 'readdress', side_effect=ReaddressUncertain('Rescan required')) as write:
            self.assertFalse(self.send('setup_readdress', {'id': 1, 'new_id': 11})['ok'])
            self.assertEqual(self.runtime.last_readdress['status'], 'uncertain')
            self.assertEqual(self.runtime.detected, [])
            self.assertFalse(self.send('setup_readdress', {'id': 1, 'new_id': 11})['ok'])
            self.assertEqual(write.call_count, 1)

    def test_readdress_duplicate_request_does_not_repeat_write(self):
        self.runtime.setup = True
        self.send('setup_scan')
        packet = {'version': 1, 'id': 'rewrite', 'seq': 20, 'type': 'setup_readdress',
                  'payload': {'id': 1, 'new_id': 11}, 'token': 'secret'}
        first = self.runtime.receive(packet, ('127.0.0.1', 1))
        again = self.runtime.receive(packet, ('127.0.0.1', 2))
        self.assertTrue(first['ok'])
        self.assertEqual(first, again)
        self.assertEqual(list(self.runtime.hardware.bus), [11])

    def test_real_backend_readdress_verifies_bus_without_hardware(self):
        bus = {1: 123.}
        writes = []
        class Timeout(Exception):
            pass
        class FakeServo:
            def __init__(self, address, disable_torque=False):
                self._id = address
                assert disable_torque
            def get_id(self, poll_hardware=False):
                if self._id not in bus:
                    raise Timeout()
                return self._id
            def set_id(self, new):
                writes.append((self._id, new))
                bus[new] = bus.pop(self._id)
                self._id = new
            def get_physical_angle(self):
                return bus[self._id]
        module = types.SimpleNamespace(LX16A=FakeServo, ServoTimeoutError=Timeout)
        hardware = LX16Hardware.__new__(LX16Hardware)
        with patch.dict('sys.modules', {'lx16a': module}), patch('time.sleep'):
            result = hardware.readdress(1, 11)
            self.assertEqual(result['status'], 'verified')
            self.assertEqual(bus, {11: 123.})
            bus[12] = 120
            with self.assertRaisesRegex(ValueError, 'occupied'):
                hardware.readdress(11, 12)
            self.assertEqual(len(writes), 1)
            with patch.object(FakeServo, 'set_id', lambda self, new: None):
                with self.assertRaises(ReaddressUncertain):
                    hardware.readdress(11, 13)


if __name__ == '__main__':
    unittest.main()

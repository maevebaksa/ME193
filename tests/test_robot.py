import unittest
from me193.robot.runtime import RobotRuntime
from me193.robot.ble import parse_me134, parse_ibeacon
from me193.robot.hardware import validate_config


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
        self.assertEqual(self.runtime.hardware.outputs, {'pump': True, 'valve': False})
        self.send('grip', {'closed': False})
        self.assertEqual(self.runtime.hardware.outputs, {'pump': False, 'valve': True})
        self.send('shutdown')
        self.runtime.tick()
        self.assertFalse(self.runtime.armed)
        self.assertEqual(self.runtime.hardware.outputs, {'pump': False, 'valve': False})

    def test_home_and_startup_nonzero_pose(self):
        self.config['scripts'] = {key: [{'command': 'pose', 'positions': {'hip': .65}, 'duration_s': .2}] for key in ('home', 'startup')}
        self.send('arm')
        for kind in ('home', 'startup'):
            self.assertTrue(self.send(kind)['ok'])
            self.runtime.tick()
            self.assertEqual(self.runtime.hardware.positions['hip'], .65)

    def test_pressure_outputs_have_bounded_pulse(self):
        self.config['pump_max_on_s'] = .3
        self.send('arm')
        self.send('pump', {'enabled': True})
        self.now = .4
        self.runtime.tick()
        self.assertFalse(self.runtime.hardware.outputs['pump'])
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


if __name__ == '__main__':
    unittest.main()

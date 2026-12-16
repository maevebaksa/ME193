"""Authenticated UDP commands drive a single nonblocking motion loop."""
import argparse
import copy
import asyncio
import hmac
import json
import math
import os
from pathlib import Path
import time
from collections import OrderedDict

from me193.shared import sample_gait, validate_gait, LOGICAL_SERVO_IDS, LEG_JOINTS
from me193.gait_catalog import INVERTED_IDS, can_pair, fingerprint, fixed_foot_catalog
from me193.foot_diagnostics import LEGS, MODEL_ID, apply_trims
from .standing import dance_pose
from .trot_entry import STAGED_IDS, TrotEntry, DURATION as ENTRY_DURATION
from .hardware import DryRunHardware, LX16Hardware, ServoBusFault, ReaddressUncertain, servo_id, validate_config, arm_limits_deg, motion_limits


def finite(value, low, high):
    if isinstance(value, bool):
        raise ValueError('Expected a number, not boolean')
    value = float(value)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'Expected finite number between {low} and {high}')
    return value


class RobotRuntime:
    def __init__(self, config, gaits, hardware=None, token='', clock=time.monotonic, gait_dir=None, setup=False, config_path=None):
        self.pivot_id = None
        self.right_pivot_id = None
        self.active_pivot_id = None
        self.driving_pivot = False
        self.drive_direction = None
        self.imu = None
        self.config, self.token, self.clock = config, token, clock
        self.gait_speed_scale = finite(config.get('gait_speed_scale', 1.0), .05, 1.0)
        self.turn_speed_scale = finite(config.get('turn_speed_scale', self.gait_speed_scale), .05, 1.)
        self.hardware = hardware or DryRunHardware(config)
        self.tracking = getattr(self.hardware,'tracking',None)
        self.requested_gait_rate = self.gait_rate = 0.
        self.previous_factor = 1.
        if self.tracking:
            mode = config.get('tracking_mode','stop')
            self.tracking.mode = mode if mode in self.tracking.MODES else 'stop'
        self.gaits = {g['id']: self.check_gait(g) for g in gaits}
        preferred=config.get('default_gait')
        self.gait_id = preferred if preferred in self.gaits else next(iter(self.gaits), None)
        # The installer sets default_gait on migration. Keep the operator's
        # selection separate and restore only compatible installed IDs.
        saved = config.get('last_gait_selection')
        if isinstance(saved, dict):
            walk, pivot = saved.get('gait'), saved.get('pivot')
            if isinstance(walk, str) and walk in self.gaits:
                self.gait_id = walk
                if isinstance(pivot, str) and can_pair(self.gaits[walk], self.gaits.get(pivot)):
                    self.pivot_id = pivot
                    right = saved.get('right_pivot')
                    if isinstance(right, str) and can_pair(self.gaits[walk], self.gaits.get(right)):
                        self.right_pivot_id = right
        self.gait_dir = Path(gait_dir) if gait_dir else None
        self.armed = False
        self.settle_depth = None
        self.inverted_ready = False
        self.estop = False
        self.state = 'disarmed'
        self.last_seen = clock()
        self.last_tick = clock()
        self.phase_time = 0.0
        self.trot_entry = None
        self.manual = dict(forward=0., turn=0., arm_x=0., arm_y=0.)
        self.steps = []
        self.step_remaining = 0.0
        self.step_command = None
        self.stand_in_progress = False
        self.owner = None
        self.sequence = {}
        self.cache = OrderedDict()
        self.dance_ready = False
        self.dance_target = None
        self.setup = setup
        self.config_path = Path(config_path) if config_path else None
        self.detected = []
        self.assigned = set()
        self.output_started = {}
        self.grip_active = False
        self.pump_deadline = None
        self.last_identify = None
        self.last_readdress = None
        self.calibration_released = False
        self.calibration_reading = {}
        self.calibration_move_until = 0.0

    def check_gait(self, value):
        gait = validate_gait(value)
        if gait.get('model_id') != self.config.get('model_id'):
            raise ValueError('Gait model_id does not match the configured robot')
        if set(gait['joints']) - set(self.config['joints']):
            raise ValueError('Gait references unknown joints')
        required_rate=gait.get('metadata',{}).get('target_slew_rad_s')
        if required_rate is not None and required_rate>finite(self.config.get('gait_slew_rad_s',1.),.05,5.)+1e-9:
            raise ValueError('Gait requires a higher target slew than this robot profile permits')
        for name, wave in gait['joints'].items():
            joint = self.config['joints'][name]
            amplitude = abs(wave['amplitude_rad'])
            if wave['offset_rad'] - amplitude < joint['min_rad'] or wave['offset_rad'] + amplitude > joint['max_rad']:
                raise ValueError(f'Gait exceeds limits for {name}')
        return gait

    def set_output(self, name, enabled):
        if not enabled:
            self.grip_active = False
            self.pump_deadline = None
        # Route air before starting the pump. Stop the pump before venting.
        if name == 'pump' and enabled:
            self._write_output('valve', True)
        if not enabled and (name == 'pump' or self.hardware.outputs['pump']):
            self._write_output('pump', False)
            self._write_output('valve', False)
            return
        self._write_output(name, enabled)

    def _write_output(self, name, enabled):
        if enabled and not self.hardware.outputs[name]:
            self.output_started[name] = self.clock()
        elif not enabled:
            self.output_started.pop(name, None)
        self.hardware.output(name, enabled)

    def stop(self, state='disarmed'):
        self.requested_gait_rate = self.gait_rate = 0.
        self.armed = False
        self.settle_depth = None
        self.inverted_ready = False
        self.trot_entry = None
        self.calibration_released = False
        self.state = state
        self.steps.clear()
        self.step_command = None
        self.stand_in_progress = False
        self.calibration_move_until = 0.0
        self.dance_ready = False
        self.dance_target = None
        self.manual = dict.fromkeys(self.manual, 0.)
        if self.tracking:
            self.tracking.reset()
        self.hardware.stop()
        self.output_started.clear()
        self.grip_active = False
        self.pump_deadline = None

    def hold_for_gait_change(self):
        """Cancel playback without releasing torque or commanding a new pose."""
        self.requested_gait_rate = self.gait_rate = 0.
        self.settle_depth = None
        self.steps.clear()
        self.step_command = None
        self.step_remaining = 0.0
        self.dance_ready = False
        self.dance_target = None
        self.manual = dict.fromkeys(self.manual, 0.)
        self.phase_time = 0.0
        self.trot_entry = None

    def telemetry(self):
        return {'state': self.state, 'armed': self.armed, 'estop': self.estop,
                'bus_ready': self.hardware.bus_ready,
                'imu': dict(self.imu.status(self.clock()) if self.imu else {'state':'not configured'},
                            strength=self.config.get('imu_strength','normal') if self.config.get('imu_level') is True else 'off'),
                'tracking': self.tracking.status(self.clock()) if self.tracking else {},
                'arm_limits_deg': arm_limits_deg(self.config),
                'foot_lift_mm': dict(self.config.get('foot_lift_mm', {})),
                'positions': dict(self.hardware.positions), 'outputs': dict(self.hardware.outputs), 'grip_active': self.grip_active,
                'pivot_id': self.pivot_id, 'right_pivot_id': self.right_pivot_id,
                'gait': self.gait_id, 'gaits': list(self.gaits), 'gait_speed_scale': self.gait_speed_scale,
                'turn_speed_scale': self.turn_speed_scale, 'gait_rate': self.gait_rate,
                'requested_gait_rate': self.requested_gait_rate,
                'drive_direction': self.drive_direction if self.requested_gait_rate else None,
                'script': {'active': self.step_command, 'remaining': len(self.steps)},
                'calibration': dict(self.calibration_reading, released=self.calibration_released and not self.armed,
                                    busy=self.clock() < self.calibration_move_until,
                                    move_remaining_s=max(0., self.calibration_move_until-self.clock())),
                'dance_ready': self.dance_ready and not self.stand_in_progress,
                'setup': {'enabled': self.setup, 'detected': self.detected, 'assignments': self.config['joints'], 'assigned': sorted(self.assigned),
                          'logical_ids': LOGICAL_SERVO_IDS, 'last_identify': self.last_identify, 'last_readdress': self.last_readdress}}

    def receive(self, packet, client=('local', 0)):
        client = client[0] if isinstance(client, tuple) else client
        request_id = packet.get('id') if isinstance(packet, dict) else None
        reply = {'version': 1, 'id': request_id, 'ok': False}
        try:
            if not isinstance(packet, dict) or packet.get('version') != 1:
                raise ValueError('Unsupported protocol version')
            if not isinstance(request_id, str) or not 1 <= len(request_id) <= 100:
                raise ValueError('id must be a nonempty string of at most 100 characters')
            if not hmac.compare_digest(str(packet.get('token', '')), self.token):
                raise ValueError('Authentication failed')
            seq = packet.get('seq')
            if isinstance(seq, bool) or not isinstance(seq, int) or seq < 0:
                raise ValueError('seq must be a nonnegative integer')
            key = (client, request_id)
            if key in self.cache:
                return self.cache[key]
            kind = packet.get('type')
            if self.armed and self.owner != client and kind not in ('status', 'estop'):
                raise ValueError('Another controller owns the armed session')
            if seq <= self.sequence.get(client, -1):
                # Share the counter only after authentication and ownership checks.
                # The rejected command must not run or feed the watchdog.
                reply['last_seq'] = self.sequence[client]
                raise ValueError('Stale sequence')
            payload = packet.get('payload', {})
            if not isinstance(payload, dict):
                raise ValueError('payload must be an object')
            if kind == 'arm':
                # A UDP retry of an unsuccessful Arm must never arm after recovery.
                self.sequence[client] = seq
            self.dispatch(kind, payload)
            self.sequence[client] = seq
            if kind == 'arm':
                self.owner = client
            if client == self.owner and kind != 'status':
                self.last_seen = self.clock()
            reply['ok'] = True
        except (ValueError, KeyError, TypeError) as exc:
            reply['error'] = str(exc)
        except Exception as exc:
            self.stop('hardware_fault')
            reply['error'] = f'Hardware fault: {exc}'
        reply['telemetry'] = self.telemetry()
        if reply['ok']:
            self.cache[(client, request_id)] = reply
            while len(self.cache) > 256:
                self.cache.popitem(last=False)
        return reply

    def calibration_stationary(self):
        if not self.armed:
            raise ValueError('Arm the robot before calibration moves or capture')
        if self.setup:
            raise ValueError('Restart without --setup for straight-position calibration')
        if self.stand_in_progress or self.step_command or self.steps or self.dance_target is not None or any(self.manual.values()):
            raise ValueError('Pause motion and finish Stand before calibration')
        if self.clock() < self.calibration_move_until:
            raise ValueError('Wait for the calibration move to finish')

    def read_calibration_angle(self, name):
        if name not in self.config['joints']:
            raise ValueError('Unknown joint')
        try:
            return finite(self.hardware.read_physical_angle(name), 0., 240.)
        except ServoBusFault:
            raise
        except Exception as exc:
            raise ValueError(f'Could not read a valid physical angle for {name}; retry the read') from exc

    def persist_servo_center(self, name, center, expected, measured=None):
        self.persist_servo_centers({name:center}, {name:expected}, measured is not None)

    def persist_servo_centers(self, centers, expected, measured=False):
        if self.config_path is None:
            raise ValueError('Servo center changes require a persistent robot configuration path')
        updated = copy.deepcopy(self.config)
        positions = dict(self.hardware.positions)
        for name, center in centers.items():
            joint = self.config['joints'][name]
            if abs(finite(expected[name],0,240)-joint['zero_deg']) > 1e-9:
                raise ValueError('Servo center changed; reload the current center and try again')
            center = finite(center,0,240)
            new_joint = updated['joints'][name]
            shift = math.radians(joint['zero_deg']-center)/joint['direction']
            new_joint.update(zero_deg=center, min_rad=joint['min_rad']+shift, max_rad=joint['max_rad']+shift)
            for field, opposite in (('min_rad','max_rad'),('max_rad','min_rad')):
                for _ in range(32):
                    raw = center+new_joint['direction']*math.degrees(new_joint[field])
                    if 0 <= raw <= 240: break
                    new_joint[field] = math.nextafter(new_joint[field],new_joint[opposite])
            for gait in self.gaits.values():
                wave = gait['joints'].get(name)
                if wave and (wave['offset_rad']-abs(wave['amplitude_rad']) < new_joint['min_rad']-1e-10
                             or wave['offset_rad']+abs(wave['amplitude_rad']) > new_joint['max_rad']+1e-10):
                    raise ValueError('Center would put stored gait '+gait['id']+' outside servo travel; centers were not changed')
            positions[name] = 0. if measured else positions[name]+shift
        validate_config(updated)
        try:
            self.save_config(updated)
        except OSError as exc:
            raise ValueError('Could not save servo center; calibration is unchanged') from exc
        for name in centers:
            self.config['joints'][name].update(updated['joints'][name])
            self.hardware.config['joints'][name].update(updated['joints'][name])
            self.hardware.positions[name] = positions[name]

    def dispatch(self, kind, payload):
        if not self.hardware.bus_ready and kind not in ('status', 'heartbeat', 'estop', 'reset_estop', 'disarm'):
            raise ValueError('Waiting for BusLinker and servo power. Retry when ready.')
        if kind == 'arm': self.calibration_released = False
        if kind == 'servo_calibration_release':
            if self.setup or set(self.config['joints']) != set(LOGICAL_SERVO_IDS):
                raise ValueError('Use the configured ten-motor robot for calibration')
            self.stop('calibration_released')
            self.calibration_released = True
            self.calibration_reading = dict(saved_all=False)
            return
        if kind == 'servo_calibration_reset_legs':
            if self.armed or self.setup or not set(LEG_JOINTS).issubset(self.config['joints']):
                raise ValueError('Disarm the configured robot before resetting leg offsets')
            expected = payload.get('expected_zero_deg')
            if not isinstance(expected, dict) or set(expected) != set(LEG_JOINTS):
                raise ValueError('Reload all eight leg centers before resetting')
            self.persist_servo_centers(dict.fromkeys(LEG_JOINTS, 120.), expected)
            self.calibration_released = False
            self.calibration_reading = {}
            return
        if kind == 'servo_calibration_capture_all':
            if self.armed or not self.calibration_released:
                raise ValueError('Release all motors before saving straight positions')
            expected = payload.get('expected_zero_deg')
            if not isinstance(expected,dict) or set(expected) != set(self.config['joints']):
                raise ValueError('Reload all ten motor centers before saving')
            angles = {name:self.read_calibration_angle(name) for name in self.config['joints']}
            self.persist_servo_centers(angles, expected, measured=True)
            self.calibration_reading = dict(saved_all=True,raw_degrees=angles,read_at=self.clock())
            return
        if kind in ('servo_calibration_read','servo_calibration_capture','servo_calibration_move') and self.tracking:
            if self.tracking.pending or self.step_command or self.steps or self.dance_target is not None or any(self.manual.values()):
                raise ValueError('Pause walking before a calibration read')
        if kind == 'servo_calibration_read':
            name = payload['joint']; angle = self.read_calibration_angle(name)
            self.calibration_reading = dict(joint=name, raw_deg=angle,
                zero_deg=self.config['joints'][name]['zero_deg'], read_at=self.clock())
            return
        if kind == 'servo_calibration_capture':
            self.calibration_stationary()
            name = payload['joint']
            if name not in self.config['joints']:
                raise ValueError('Unknown joint')
            expected = finite(payload['expected_zero_deg'], 0, 240)
            if abs(expected-self.config['joints'][name]['zero_deg']) > 1e-9:
                raise ValueError('Servo center changed; reload the current center and try again')
            angle = self.read_calibration_angle(name)
            self.persist_servo_center(name, angle, expected, measured=angle)
            self.calibration_reading = dict(joint=name, raw_deg=angle, zero_deg=angle, read_at=self.clock())
            return
        if kind == 'servo_calibration_move':
            self.calibration_stationary()
            names = payload.get('joints')
            if not isinstance(names, list) or not names or any(not isinstance(n,str) or n not in self.config['joints'] for n in names) or len(set(names)) != len(names):
                raise ValueError('Select valid distinct joints to calibrate')
            if ('raw_deg' in payload) == ('delta_deg' in payload):
                raise ValueError('Specify one raw angle or one small jog')
            if 'delta_deg' in payload:
                if len(names) != 1:
                    raise ValueError('Jog one joint at a time')
                delta = finite(payload['delta_deg'], -1., 1.)
                raw = finite(self.read_calibration_angle(names[0])+delta, 0., 240.)
            else:
                raw = finite(payload['raw_deg'], 0., 240.)
            targets = {}
            for name in names:
                joint = self.config['joints'][name]
                target = math.radians(raw-joint['zero_deg'])/joint['direction']
                if not joint['min_rad']-1e-10 <= target <= joint['max_rad']+1e-10:
                    raise ValueError('Calibration target exceeds configured physical travel')
                targets[name] = max(joint['min_rad'], min(joint['max_rad'], target))
            duration = 3000 if len(names)>1 else 1000
            if any(name in LEG_JOINTS for name in names):
                self.dance_ready = False
                self.inverted_ready = False
                self.phase_time = 0.
                self.trot_entry = None
            self.hardware.move(targets, duration_ms=duration)
            self.calibration_move_until = self.clock()+duration/1000
            self.calibration_reading = dict(joint=names[0] if len(names)==1 else None,
                raw_deg=None, zero_deg=self.config['joints'][names[0]]['zero_deg'] if len(names)==1 else None,
                read_at=None)
            return
        if self.clock() < self.calibration_move_until and kind in ('dance','dance_stand','manual','servo','grip','home','startup','trot_stand','shutdown','script','gait_upload','gait_select','gait_run','gait_speed'):
            if kind == 'manual' and not any(finite(payload.get(k,0),-1,1) for k in self.manual):
                self.manual = dict.fromkeys(self.manual, 0.)
                return
            raise ValueError('Wait for the calibration move to finish')
        if kind == 'arm_limits_deg':
            if self.setup or self.armed or not self.config.get('arm_joints'):
                raise ValueError('Disarm the configured robot before changing arm travel')
            limits = arm_limits_deg({'arm_limits_deg':payload})
            updated = dict(self.config, arm_limits_deg=limits)
            updated.pop('arm_limit_deg',None)
            for name in updated['arm_joints']:
                motion_limits(updated,name)
            try:
                self.save_config(updated)
            except OSError as exc:
                raise ValueError('Could not save arm travel') from exc
            self.config.pop('arm_limit_deg',None)
            self.config['arm_limits_deg'] = limits
            return
        if kind == 'foot_lift_mm':
            if self.setup or self.config.get('model_id') != MODEL_ID or not self.config_path:
                raise ValueError('Foot trims require a configured outward120 Pi')
            if self.armed:
                self.calibration_stationary()
            if set(payload) != set(LEGS):
                raise ValueError('Supply all four foot heights')
            trims = {leg: finite(payload[leg], -5, 5) for leg in LEGS}
            updated = dict(self.config, foot_lift_mm=trims)
            from .standing import standing_pose
            standing_pose(updated)
            try:
                self.save_config(updated)
            except OSError as exc:
                raise ValueError('Could not save foot heights') from exc
            self.config['foot_lift_mm'] = trims
            return
        if kind == 'imu_recalibrate':
            if self.setup or not self.imu:
                raise ValueError('Configure the IMU in Drive first')
            if self.armed:
                self.calibration_stationary()
                if self.settle_depth is not None:
                    raise ValueError('Wait for feet to settle before recalibrating')
            self.imu.recalibrate()
            return
        if kind == 'imu_correction':
            from .imu import STRENGTHS
            strength = payload.get('strength')
            if strength not in ('off', *STRENGTHS):
                raise ValueError('Unknown IMU correction strength')
            if self.setup:
                raise ValueError('Exit motor setup before adjusting the IMU')
            if self.armed:
                self.calibration_stationary()
            if strength != 'off' and (not self.imu or self.imu.status(self.clock())['state'] != 'ready'):
                raise ValueError('IMU not ready. Check imu_axes, I2C and stationary calibration.')
            settings = dict(imu_level=strength != 'off')
            if strength != 'off':
                settings['imu_strength'] = strength
            try:
                self.save_config(dict(self.config, **settings))
            except OSError as exc:
                raise ValueError('Could not save IMU correction') from exc
            self.config.update(settings)
            return
        if kind == 'tracking_mode':
            if not self.tracking or not self.config_path or self.setup:
                raise ValueError('Tracking modes require the updated hardware Pi')
            mode = payload.get('mode')
            if mode not in self.tracking.MODES:
                raise ValueError('Unknown tracking mode')
            if self.tracking.fault:
                raise ValueError('Check the joint and complete Stand before changing modes')
            if self.armed:
                self.calibration_stationary()
            try:
                self.save_config(dict(self.config, tracking_mode=mode))
            except OSError as exc:
                raise ValueError('Could not save tracking mode') from exc
            self.config['tracking_mode'] = self.tracking.mode = mode
            self.tracking.reset()
            return
        if kind == 'gait_speed':
            scale = finite(payload['scale'], .05, 1.)
            if self.stand_in_progress or self.step_command or self.steps or self.dance_target is not None or any(self.manual.values()):
                raise ValueError('Pause motion before changing speed; no disarm needed')
            updated = copy.deepcopy(self.config)
            # Older clients have a single control for both directions.
            turn_scale = finite(payload.get('turn_scale',scale),.05,1.)
            updated['gait_speed_scale'] = scale
            updated['turn_speed_scale'] = turn_scale
            try:
                self.save_config(updated)
            except OSError as exc:
                raise ValueError('Could not save speed; previous speed is unchanged') from exc
            self.config['gait_speed_scale'] = scale
            self.gait_speed_scale = scale
            self.turn_speed_scale = self.config['turn_speed_scale'] = turn_scale
            return
        if kind == 'servo_center':
            if self.armed:
                raise ValueError('Disarm before changing a servo center')
            if self.config_path is None:
                raise ValueError('Servo center changes require a persistent robot configuration path')
            name = payload['joint']
            if name not in self.config['joints']:
                raise ValueError('Unknown joint')
            joint = self.config['joints'][name]
            previous = finite(payload['expected_zero_deg'], 0, 240)
            if abs(previous - joint['zero_deg']) > 1e-9:
                raise ValueError('Servo center changed; reload the current center and try again')
            self.persist_servo_center(name, payload['zero_deg'], previous)
            return
        if isinstance(kind, str) and kind.startswith('setup_'):
            if not self.setup or self.armed:
                raise ValueError('Start service with --setup and keep it disarmed for setup commands')
            if kind == 'setup_scan':
                maximum = int(finite(payload.get('max_id', 64), 1, 253))
                self.detected = self.hardware.scan(maximum)
            elif kind == 'setup_identify':
                address = servo_id(payload['id'])
                if address not in [d['id'] for d in self.detected]:
                    raise ValueError('Scan and select a detected servo first')
                if self.estop:
                    raise ValueError('Reset emergency stop before identify')
                self.last_identify = self.hardware.identify(address, finite(payload.get('delta_deg', 3), -3, 3))
                for item in self.detected:
                    if item['id'] == address:
                        item['angle_deg'] = self.last_identify['angle_deg']
            elif kind == 'setup_readdress':
                if self.estop:
                    raise ValueError('Reset emergency stop before changing a servo ID')
                old_id, new_id = servo_id(payload['id']), servo_id(payload['new_id'])
                if old_id not in [d['id'] for d in self.detected]:
                    raise ValueError('Scan and select a detected source servo first')
                self.last_readdress = {'old_id': old_id, 'new_id': new_id, 'status': 'rejected'}
                try:
                    result = self.hardware.readdress(old_id, new_id)
                except ReaddressUncertain as exc:
                    self.detected = []
                    self.last_readdress.update(status='uncertain', error=str(exc))
                    raise ValueError(str(exc)) from exc
                updated = copy.deepcopy(self.config)
                for joint in updated['joints'].values():
                    if joint['id'] == old_id:
                        joint['id'] = new_id
                updated['calibrated'] = False
                try:
                    self.save_config(updated)
                except Exception as exc:
                    self.detected = []
                    self.config['calibrated'] = False
                    self.last_readdress.update(status='uncertain', error=f'Bus ID changed, but configuration save failed: {exc}')
                    raise ValueError('Bus ID changed, but configuration save failed. Rescan and reassign before use.') from exc
                self.config.clear()
                self.config.update(updated)
                self.detected = [dict(item, id=new_id, angle_deg=result['angle_deg']) if item['id'] == old_id else item for item in self.detected]
                self.last_readdress = result
            elif kind == 'setup_assign':
                name = payload['joint']
                if name not in self.config['joints']:
                    raise ValueError('Unknown joint')
                address = servo_id(payload['id'])
                if address not in [d['id'] for d in self.detected]:
                    raise ValueError('Servo must be detected before assignment')
                joint = dict(self.config['joints'][name])
                joint.update(id=address, zero_deg=finite(payload['zero_deg'], 0, 240),
                    direction=finite(payload['direction'], -1, 1),
                    min_rad=finite(payload['min_rad'], -4.2, 4.2), max_rad=finite(payload['max_rad'], -4.2, 4.2))
                if joint['direction'] not in (-1, 1) or joint['min_rad'] >= joint['max_rad']:
                    raise ValueError('Direction must be +/-1 and min must be less than max')
                for value in (joint['min_rad'], joint['max_rad']):
                    finite(joint['zero_deg'] + joint['direction'] * math.degrees(value), 0, 240)
                if any(other != name and other in self.assigned and j['id'] == address for other, j in self.config['joints'].items()):
                    raise ValueError('That motor has already been assigned to another joint')
                self.config['joints'][name] = joint
                self.assigned.add(name)
                self.config['calibrated'] = False
                self.save_config()
            elif kind == 'setup_complete':
                if payload.get('confirmed') is not True or self.assigned != set(self.config['joints']):
                    raise ValueError('Assign every joint and explicitly confirm measured calibration')
                ids = [j['id'] for j in self.config['joints'].values()]
                if len(ids) != len(set(ids)):
                    raise ValueError('Servo IDs must be unique')
                self.config['calibrated'] = True
                self.save_config()
            else:
                raise ValueError('Unknown setup command')
            return
        if kind in ('status', 'heartbeat'):
            return
        if kind == 'estop':
            self.estop = True
            self.stop('estopped')
            return
        if kind == 'reset_estop':
            if self.armed:
                raise ValueError('Disarm first')
            self.estop = False
            self.state = 'disarmed'
            return
        if kind == 'disarm':
            self.stop()
            return
        if kind == 'arm':
            if self.setup:
                raise ValueError('Restart without --setup to arm the robot')
            if self.estop:
                raise ValueError('Reset the emergency stop before arming')
            self.hardware.arm()
            self.armed = True
            self.state = 'armed'
            self.last_seen = self.clock()
            return
        if self.tracking and self.tracking.fault:
            if kind in ('script','gait_run','servo','dance','dance_stand') or (kind=='manual' and any(payload.get(k) for k in self.manual)):
                raise ValueError('Tracking fault on '+self.tracking.fault+'. Support robot and check joint before Stand.')
        if kind == 'gait_run':
            if self.setup or self.estop or self.stand_in_progress:
                raise ValueError('Finish Stand or clear the stop before choosing a gait')
            gait = self.gaits.get(payload['id'])
            if not gait or fingerprint(gait) != payload.get('fingerprint'):
                raise ValueError('Gait unavailable or different on Pi. Update both devices.')
            self.check_gait(gait)
            pivot_id = payload.get('pivot_id')
            right_id = payload.get('right_pivot_id')
            if right_id is not None and pivot_id is None:
                raise ValueError('Choose a left pivot before setting a right pivot.')
            for key, selected in [('pivot', pivot_id), ('right_pivot', right_id)]:
                if selected is None:
                    continue
                pivot = self.gaits.get(selected) if isinstance(selected, str) else None
                if not can_pair(gait,pivot) or fingerprint(pivot) != payload.get(key+'_fingerprint'):
                    raise ValueError('Incompatible or missing pivot. Update both devices.')
                self.check_gait(pivot)
            run = payload.get('run') is True and pivot_id is None
            if run and not self.armed:
                raise ValueError('Disarmed. Choose the gait again.')
            # Never run a preview across orientations or before inverted stand.
            if self.config.get('model_id')==MODEL_ID and (
                    gait['id'] in INVERTED_IDS or self.gait_id in INVERTED_IDS
                    or any(self.hardware.positions[l+'_knee']<0 for l in LEGS)):
                run = False
            setup = self.turn_setup(gait) if run else []
            self.select_gait(gait['id'], pivot_id, right_id)
            if run:
                self.stand_in_progress = bool(setup)
                self.steps = setup + [{'command':'forward', 'cycles':1}]
            return
        if kind in ('gait_upload', 'gait_select'):
            if self.stand_in_progress:
                raise ValueError('Wait for Stand to finish before changing gaits')
            if kind == 'gait_upload':
                gait = self.check_gait(payload['gait'])
                if self.gait_dir:
                    # No externally supplied filenames or executable programming.
                    import hashlib
                    path = self.gait_dir / (hashlib.sha256(gait['id'].encode()).hexdigest() + '.json')
                    temp = path.with_suffix('.tmp')
                    try:
                        self.gait_dir.mkdir(parents=True, exist_ok=True)
                        temp.write_text(json.dumps(gait, indent=2), encoding='utf-8')
                        temp.replace(path)
                    except OSError as exc:
                        raise ValueError('Could not save gait; the active gait is unchanged') from exc
                if gait['id'] in (self.gait_id,self.pivot_id,self.right_pivot_id):
                    self.hold_for_gait_change()
                    self.pivot_id = self.right_pivot_id = None
                    self.driving_pivot = False
                self.gaits[gait['id']] = gait
            else:
                if payload['id'] not in self.gaits:
                    raise ValueError('Unknown gait')
                self.select_gait(payload['id'], None)
            return
        if not self.armed:
            raise ValueError('Arm the robot first')
        if kind == 'dance':
            if not self.dance_ready or self.stand_in_progress:
                raise ValueError('Start Dance stance and wait for it to finish')
            axes = [finite(payload.get(k, 0), -1, 1) for k in ('sway', 'bow', 'height')]
            inverted = self.gaits[self.gait_id] if self.gait_id in INVERTED_IDS else None
            self.dance_target = dance_pose(self.config, *axes, gait=inverted)
            self.dance_until = self.clock() + .30
            return
        if kind == 'manual':
            self.dance_target = None
            if self.stand_in_progress:
                # A release cancels queued walking without interrupting the stand.
                if not any(payload.get(k,0) for k in self.manual):
                    self.steps = self.steps[:1] if self.step_command is None else []
                return
            values = {key: finite(payload.get(key, 0), -1, 1) for key in self.manual}
            if values['turn'] and not self.turning_allowed():
                values['turn'] = 0.
            self.steps.clear()
            self.step_command = None
            if values['forward'] or values['turn']:
                self.check_orientation(self.gaits.get(self.gait_id))
            if any(values.values()):
                self.dance_ready = False
            if (values['forward'] or values['turn']) and self.phase_time==0:
                setup = self.turn_setup(self.gaits.get(self.gait_id))
                if setup:
                    self.manual = dict.fromkeys(self.manual,0.)
                    self.steps = setup
                    self.stand_in_progress = True
                    return
            self.manual = values
            if not (values["forward"] or values["turn"]):
                self.requested_gait_rate = self.gait_rate = 0.
        elif kind == 'servo':
            self.dance_ready = False
            self.dance_target = None
            if self.stand_in_progress:raise ValueError('Wait for Stand to finish before positioning a joint')
            self.steps.clear()
            self.step_command = None
            self.manual = dict.fromkeys(self.manual, 0.)
            self.settle_depth = None
            self.hardware.move({payload['joint']: float(payload['position_rad'])})
        elif kind == 'grip_pump':
            if self.config.get('gripper', {}).get('type') != 'pneumatic':
                raise ValueError('Hold-to-pump requires a pneumatic gripper')
            if self.pump_deadline is None:
                self.grip(True)
            self.pump_deadline = self.clock() + .5
        elif kind == 'grip_hold':
            self.hold_grip()
        elif kind == 'grip':
            if not isinstance(payload.get('closed'), bool):
                raise ValueError('closed must be boolean')
            self.grip(payload['closed'])
        elif kind in ('pump', 'valve'):
            if not isinstance(payload.get('enabled'), bool):
                raise ValueError('enabled must be boolean')
            if self.grip_active and payload['enabled']:
                raise ValueError('Release the gripper before starting a manual pulse')
            self.set_output(kind, payload['enabled'])
        elif kind in ('script', 'home', 'startup', 'trot_stand', 'dance_stand', 'shutdown'):
            if self.stand_in_progress and kind == 'script':raise ValueError('Wait for Stand to finish before starting a path')
            if kind in ('home','startup') and self.gait_id in INVERTED_IDS:
                raise ValueError('Inverted gait selected. Support robot upside down and use Trot Stand.')
            if kind == 'dance_stand':
                if self.stand_in_progress:
                    raise ValueError('Wait for Stand to finish before Dance')
                inverted = self.gaits[self.gait_id] if self.gait_id in INVERTED_IDS else None
                if inverted:
                    self.check_trim_reach(inverted)
                steps = [{'command':'pose', 'positions':dance_pose(self.config, gait=inverted), 'duration_s':5.}]
            elif kind == 'trot_stand':
                from .standing import trot_stance
                ids = [*STAGED_IDS,'hardware-outward120-banked-pivot',
                       'hardware-outward120-bank-left','hardware-outward120-bank-right',
                       'hardware-outward120-pivot-left','hardware-outward120-pivot-right', 'hardware-outward120-four-leg-fast',
                       'hardware-outward120-four-leg-speed', 'hardware-outward120-four-leg-high-clearance']
                trot = self.gaits.get(self.gait_id) if self.gait_id in ids or self.gait_id in INVERTED_IDS else next(
                    (self.gaits[i] for i in ids if i in self.gaits), None)
                self.check_trim_reach(trot)
                steps = [{'command':'pose','positions':trot_stance(self.config,trot),'duration_s':5.}]
            elif kind in ('home','startup') and self.config.get('model_id') in ('me193-cad-clearance-v4','me193-hardware-forward120-v1','me193-hardware-outward120-v2'):
                from .standing import standing_pose
                steps = [{'command': 'pose', 'positions': standing_pose(self.config), 'duration_s': 5.0}]
            elif kind == 'home':
                # Home is the calibrated midpoint, independent of gait phase.
                steps = [{'command': 'pose', 'positions': dict.fromkeys(self.config['joints'], 0.), 'duration_s': 3.0}]
            else:
                steps = payload.get('steps') if kind == 'script' else self.config.get('scripts', {}).get(kind)
            if steps is None:
                if kind in ('home', 'startup'):
                    steps = [{'command': 'pose', 'positions': self.config.get('home', {})}]
                else:
                    steps = [{'command': 'disarm'}]
            checked = self.validate_steps(steps)
            self.dance_ready = kind == 'dance_stand'
            self.dance_target = None
            self.settle_depth = None
            if kind in ('home','startup','trot_stand','dance_stand'):
                self.inverted_ready = False
            if kind in ('home','startup','trot_stand','dance_stand') and self.tracking:
                self.tracking.reset()
            self.stand_in_progress = kind in ('home','startup','trot_stand','dance_stand') and self.config.get('model_id') == MODEL_ID
            # Legacy models do not enter the guarded stand completion path.
            if kind in ('home','startup') and not self.stand_in_progress:
                self.phase_time = 0.
                self.trot_entry = None
            if kind=='script' and checked and checked[0]['command'] in ('forward','backward','left','right'):
                setup=self.turn_setup(self.gaits.get(self.gait_id))
                if setup:
                    self.stand_in_progress=True
                    checked=setup+checked
            self.manual = dict.fromkeys(self.manual, 0.)
            self.steps = checked
            self.step_command = None
            self.step_remaining = 0
        else:
            raise ValueError(f'Unknown command: {kind}')

    def check_trim_reach(self, gait):
        for candidate in (gait, self.gaits.get(self.pivot_id), self.gaits.get(self.right_pivot_id)):
            if not candidate:
                continue
            minimum = candidate.get('metadata',{}).get('min_trim_mm')
            if minimum is None:
                continue
            for leg,trim in self.config.get('foot_lift_mm',{}).items():
                if trim < minimum:
                    raise ValueError(f"{candidate['name']} requires {leg.upper()} trim of {minimum} mm or higher")

    def check_orientation(self, gait):
        if not gait or self.config.get('model_id')!=MODEL_ID:
            return
        if gait['id'] in INVERTED_IDS:
            self.check_trim_reach(gait)
            if not self.inverted_ready or any(self.hardware.positions[l+'_knee']>=0 or self.hardware.positions[l+'_hip']>=0 for l in LEGS):
                raise ValueError('Support upside down and use Trot Stand before inverted walking')
        elif any(self.hardware.positions[l+'_knee']<0 for l in LEGS):
            raise ValueError('Support upright and complete Stand before upright walking')

    def turn_setup(self, gait):
        self.check_orientation(gait)
        meta = (gait or {}).get('metadata', {})
        if not (meta.get('pivot_direction') or meta.get('bank_direction')):
            return []
        from .standing import trot_stance
        pose=trot_stance(self.config,gait)
        if all(abs(self.hardware.positions[n]-q)<.04 for n,q in pose.items()):
            return []
        return self.validate_steps([dict(command='pose',positions=pose,duration_s=5.)])

    def turning_allowed(self):
        if self.pivot_id:
            return True
        return self.gaits.get(self.gait_id,{}).get('metadata',{}).get('allow_turning',True)

    def validate_steps(self, steps):
        if not isinstance(steps, list) or len(steps) > 200:
            raise ValueError('A script must be a list with at most 200 steps')
        result = []
        for step in steps:
            command = step['command']
            if command not in ('forward', 'backward', 'left', 'right', 'grab', 'release', 'wait', 'pose', 'disarm'):
                raise ValueError(f'Invalid script command: {command}')
            if command in ('left','right') and not self.turning_allowed():
                raise ValueError('Turning is disabled for this gait: select a separately qualified turning gait')
            copy = dict(step)
            copy['cycles'] = finite(step.get('cycles', 1), 0, 1000)
            if command == 'pose':
                selected=copy.get('use_selected_gait',False)
                if not isinstance(selected,bool):raise ValueError('use_selected_gait must be boolean')
                if selected:
                    gait=self.gaits.get(self.gait_id)
                    if gait is None:raise ValueError('Select a gait before using its setup pose')
                    copy['positions']=sample_gait(gait,0.)
                copy['duration_s'] = finite(copy.get('duration_s', 1), 0.05, 60)
                for name, value in copy['positions'].items():
                    finite(value, *motion_limits(self.config,name))
            result.append(copy)
        return result

    def pivot_for(self, command):
        if command == 'right' and self.right_pivot_id:
            return self.right_pivot_id
        return self.pivot_id

    def select_gait(self, gait_id, pivot_id, right_id=None):
        # Validation is complete. Stop the previous command even on a failed save.
        self.hold_for_gait_change()
        selection = {'gait': gait_id, 'pivot': pivot_id}
        if right_id is not None:
            selection['right_pivot'] = right_id
        if self.config_path and self.config.get('last_gait_selection') != selection:
            try:
                self.save_config(dict(self.config, last_gait_selection=selection))
            except OSError as exc:
                raise ValueError('Could not save gait selection. Previous selection retained.') from exc
            self.config['last_gait_selection'] = selection
        self.gait_id = gait_id
        self.pivot_id = pivot_id
        self.right_pivot_id = right_id
        self.driving_pivot = False

    def save_config(self, config=None):
        if self.config_path:
            temp = self.config_path.with_suffix('.tmp')
            temp.write_text(json.dumps(self.config if config is None else config, indent=2), encoding='utf-8')
            temp.replace(self.config_path)

    def hold_grip(self):
        # Only a live Deck pump command can enter hold. A late X-up must
        # never re-energize the valve after release or interrupt a script.
        if self.pump_deadline is not None:
            self._write_output('pump', False)
            self.pump_deadline = None

    def grip(self, closed):
        poses = self.config.get('gripper', {})
        if poses.get('type') == 'pneumatic':
            self.set_output('pump', closed)
            self.grip_active = closed
            self.pump_deadline = None
            return
        positions = poses.get('closed' if closed else 'open', {})
        if not positions:
            raise ValueError('Configure gripper open/closed joint positions first')
        self.hardware.move(positions)

    def settle_inverted_feet(self, dt):
        """Remove tilt correction and swing lift vertically, without advancing phase."""
        from me193.leg_coordinates import planar_fk, planar_ik
        from .trajectory_transition import slew_foot_targets
        if not self.inverted_ready or self.stand_in_progress or (self.tracking and self.tracking.fault):
            self.settle_depth = None
            return
        current = self.hardware.positions
        target = {}
        try:
            for leg in LEGS:
                hip,knee = leg+'_hip',leg+'_knee'
                x,_ = planar_fk(current[hip],current[knee])
                depth = self.settle_depth - self.config.get('foot_lift_mm',{}).get(leg,0.)
                h,k = planar_ik(x,depth/1000)
                target[hip],target[knee] = -h,-k
            step = slew_foot_targets(self.config,current,target,dt,
                                     min(1.5,self.config.get('gait_slew_rad_s',1.)),inverted=True)
        except ValueError:
            # Never force a transition past a calibrated limit.
            self.settle_depth = None
            return
        if all(abs(step[n]-target[n]) < 1e-8 for n in target):
            self.settle_depth = None
        if any(abs(step[n]-current[n]) > 1e-9 for n in step):
            self.hardware.move(step,duration_ms=max(1,round(dt*1000)))

    def tick(self):
        started = time.monotonic()
        self.requested_gait_rate = self.gait_rate = 0.
        now = self.clock()
        dt = min(max(now - self.last_tick, 0), 0.1)
        self.last_tick = now
        if not self.armed:
            if not self.hardware.bus_ready:
                self.hardware.poll_bus(now)
                if self.hardware.bus_ready and not self.estop:
                    self.state = 'disarmed'
                    self.calibration_reading = {}
            return
        if now - self.last_seen > self.config.get('watchdog_s', 0.75):
            self.stop('watchdog_timeout')
            return
        if self.pump_deadline is not None and now >= self.pump_deadline:
            self.hold_grip()
        # A grab keeps the valve energized even while the pump is paused.
        if not self.grip_active:
            for name in ('pump', 'valve'):
                limit = finite(self.config.get(f'{name}_max_on_s', 3.0), 0.05, 30)
                if self.hardware.outputs[name] and now - self.output_started.get(name, now) >= limit:
                    self.set_output(name, False)
        if self.tracking and not self.tracking.fault:
            self.tracking.collect(now)
            walking = bool(self.manual['forward'] or self.manual['turn'] or
                           self.step_command in ('forward','backward','left','right'))
            self.tracking.advance(dt,walking or self.dance_target is not None)
            if self.tracking.fault:
                self.hold_for_gait_change()
        factor = self.tracking.factor if self.tracking else 1.
        gait = self.gaits.get(self.gait_id)
        forward, turn = self.manual['forward'], self.manual['turn']
        if self.step_command:
            # Account for the previous tick's progress, including staged entry.
            self.step_remaining -= dt if self.step_command=='wait' else dt*self.previous_factor
            if self.step_remaining <= 0:
                self.step_command = None
                if self.stand_in_progress:
                    self.stand_in_progress = False
                    self.driving_pivot = False
                    self.inverted_ready = self.gait_id in INVERTED_IDS
                    self.phase_time = 0.
                    self.trot_entry = None
        # Instantaneous steps may be consumed together; bounded by script length.
        while not self.step_command and self.steps:
            step = self.steps.pop(0)
            command = step['command']
            if command in ('grab', 'release'):
                self.grip(command == 'grab')
            elif command == 'pose':
                self.settle_depth = None
                self.hardware.move(step['positions'],duration_ms=round(step.get('duration_s',1.0)*1000))
                if step.get('use_selected_gait',False):
                    self.phase_time = 0.0
                    self.trot_entry = None
                self.step_command = 'wait'
                self.step_remaining = step.get('duration_s', 1.0)
            elif command == 'disarm':
                self.stop()
                return
            else:
                self.step_command = command
                selected = self.gaits[self.pivot_for(command)] if self.pivot_id and command in ('left','right') else gait
                step_scale = self.turn_speed_scale if command in ('left','right') else self.gait_speed_scale
                self.step_remaining = step['cycles'] / (selected['frequency_hz'] * step_scale if command != 'wait' and gait else 1)
        if self.step_command:
            forward = {'forward': 1, 'backward': -1}.get(self.step_command, 0)
            turn = {'left': -1, 'right': 1}.get(self.step_command, 0)
        if self.pivot_id and (forward or turn):
            # Diagonal input selects one trajectory. A small hysteresis band
            # prevents the two gaits alternating near a 45-degree stick angle.
            pivoting = abs(turn) > abs(forward)
            if forward and turn and abs(abs(turn)-abs(forward)) < .10:
                pivoting = self.driving_pivot
            pivot_id = self.pivot_for('right' if turn > 0 else 'left')
            if pivoting != self.driving_pivot or (pivoting and pivot_id != self.active_pivot_id):
                self.phase_time = 0.
                self.trot_entry = None
                self.driving_pivot = pivoting
            if pivoting:
                self.active_pivot_id = pivot_id
                gait = self.gaits[pivot_id]
                forward = 0.
            else:
                turn = 0.
            self.check_orientation(gait)
        if gait and gait.get('metadata',{}).get('pivot_direction') and turn:
            # Never blend opposing trajectories on diagonal stick input.
            forward = 0.
        self.previous_factor = factor
        if gait and (forward or turn):
            if gait['id'] in INVERTED_IDS:
                self.check_orientation(gait)
            trajectory = 'trajectory' in gait
            drive_rate = min(1.,abs(forward)+abs(turn)) if trajectory else 1.
            # Select after pivot hysteresis. Keep phase and slew on the same clock.
            if abs(turn)>abs(forward):
                self.drive_direction = 'right' if turn>0 else 'left'
                motion_scale = self.turn_speed_scale
            else:
                self.drive_direction = 'straight' if forward>0 else 'reverse'
                motion_scale = self.gait_speed_scale
            delta = dt * motion_scale * drive_rate * factor
            entry_targets = None
            if gait['id'] in STAGED_IDS and self.config.get('model_id') == MODEL_ID:
                if self.phase_time == 0 and self.trot_entry is None:
                    entry = TrotEntry(self.config,self.hardware.positions,gait)
                    if entry.needed:
                        self.trot_entry = entry
                if self.trot_entry:
                    used = min(delta, ENTRY_DURATION-self.trot_entry.elapsed)
                    self.trot_entry.elapsed += used
                    if self.step_command:
                        self.step_remaining += used / (motion_scale * drive_rate)
                    delta -= used
                    if self.trot_entry.elapsed >= ENTRY_DURATION:
                        self.trot_entry = None
                    else:
                        entry_targets = self.trot_entry.sample(self.trot_entry.elapsed)
            # Integrate signed time so changing direction mid-step retraces
            # the current phase instead of jumping to its phase reflection.
            signed_walk = gait.get('metadata',{}).get('retain_leg_paths') is True
            self.requested_gait_rate = round(motion_scale*drive_rate, 5) if delta else 0.
            self.gait_rate = round(delta/dt, 5) if dt else 0.
            self.phase_time += -delta if signed_walk and forward < 0 else delta
            moving = sample_gait(gait, self.phase_time, command='forward' if signed_walk or forward >= 0 else 'backward')
            turning = sample_gait(gait, self.phase_time, command='right' if turn >= 0 else 'left')
            denominator = (abs(forward) + abs(turn)) if trajectory else max(1., abs(forward) + abs(turn))
            targets = {}
            for name, value in moving.items():
                if name in self.config.get('arm_joints', []):
                    continue
                center = gait['joints'][name]['offset_rad']
                targets[name] = center + ((value-center)*abs(forward) + (turning[name]-center)*abs(turn))/denominator
            self.settle_depth = None
            if entry_targets is None:
                apply_trims(self.config, targets)
                if self.imu and gait['id'] in INVERTED_IDS and self.config.get('imu_level') is True:
                    from .imu import level
                    self.settle_depth = gait['metadata'].get('stance_mm')
                    targets = level(self.config, targets, self.imu.sample, now)
            else:
                targets = entry_targets
            if 'paddle' in gait or 'trajectory' in gait:
                # Use the verified gait rate within the configured robot ceiling.
                rate=finite(gait.get('metadata',{}).get('target_slew_rad_s',self.config.get('gait_slew_rad_s',1.0)),.05,5.)
                rate *= motion_scale * drive_rate * factor
                if self.config.get('model_id') == 'me193-hardware-outward120-v2':
                    from .trajectory_transition import slew_foot_targets
                    targets=slew_foot_targets(self.config,self.hardware.positions,targets,dt,rate,
                                              inverted=gait['id'] in INVERTED_IDS)
                else:
                    for name,value in targets.items():
                        current=self.hardware.positions[name]
                        targets[name]=current+max(-rate*dt,min(rate*dt,value-current))
            self.hardware.move(targets,duration_ms=max(1,round(dt*1000)))
        elif self.dance_target is not None and dt > 0:
            if now >= self.dance_until:
                self.dance_target = None
            else:
                # Scale all joint deltas together to preserve coordinated motion.
                current = self.hardware.positions
                delta = {n:q-current[n] for n,q in self.dance_target.items()}
                peak = max(map(abs, delta.values()))
                if peak:
                    fraction = min(1., 1.2 * dt * factor / peak)
                    self.hardware.move({n:current[n]+fraction*d for n,d in delta.items()},
                                       duration_ms=max(1,round(dt*1000)))
        elif self.settle_depth is not None and dt > 0:
            self.settle_inverted_feet(dt)
        arm_joints = self.config.get('arm_joints', [])
        targets = {}
        for name, axis in zip(arm_joints, ('arm_x', 'arm_y')):
            if not self.manual[axis]:
                continue
            low, high = motion_limits(self.config,name)
            current = self.hardware.positions[name]
            # Never snap a physically displaced joint to the nearest endpoint.
            if not low <= current <= high:
                continue
            value = current + self.manual[axis] * dt * self.config.get('arm_speed_rad_s', 0.5)
            target = max(low,min(high,value))
            if target != current:
                targets[name] = target
        if targets:
            self.hardware.move(targets,duration_ms=max(1,round(dt*1000)))

        if self.tracking and not self.tracking.fault and (self.dance_target is not None or (gait and (forward or turn))):
            if time.monotonic()-started < .008:
                self.tracking.request(self.hardware.positions,now)
            else:
                self.tracking.skip()


class UDPProtocol(asyncio.DatagramProtocol):
    def __init__(self, runtime):
        self.runtime = runtime

    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data, addr):
        if len(data) > 60000:
            return
        try:
            packet = json.loads(data)
            reply = self.runtime.receive(packet, addr)
        except (ValueError, UnicodeDecodeError):
            reply = {'version': 1, 'id': None, 'ok': False, 'error': 'Invalid JSON'}
        self.transport.sendto(json.dumps(reply, allow_nan=False).encode(), addr)


async def run_control_loop(runtime,period_s=.02,clock=None,sleep=asyncio.sleep):
    """Schedule nominal 50 Hz ticks including I/O time, without catch-up bursts."""
    if not math.isfinite(period_s) or period_s<=0:
        raise ValueError('Control period must be positive and finite')
    clock=clock or time.monotonic
    deadline=clock()
    while True:
        try:
            runtime.tick()
        except Exception as exc:
            runtime.stop('hardware_fault')
            print(f'Runtime stopped: {exc}',flush=True)
        deadline+=period_s
        now=clock()
        if deadline<now:
            deadline+=math.ceil((now-deadline)/period_s)*period_s
        await sleep(max(0.,deadline-now))


async def serve(args):
    config = json.loads(Path(args.config).read_text(encoding='utf-8'))
    # Calibration recovery must not depend on old gaits fitting newly measured limits.
    if args.setup:
        gaits = []
    elif config.get('model_id') == MODEL_ID:
        gaits = [g for _, g in fixed_foot_catalog(args.gaits, config)]
    else:
        gaits = [json.loads(p.read_text(encoding='utf-8')) for p in Path(args.gaits).glob('*.json')]
    token = os.environ.get('ME193_TOKEN', '')
    if not token:
        raise SystemExit('Set ME193_TOKEN to a shared secret before starting the UDP service')
    hardware = LX16Hardware(config, setup=args.setup) if args.hardware else DryRunHardware(config)
    runtime = RobotRuntime(config, gaits, hardware, token=token, gait_dir=args.gaits, setup=args.setup, config_path=args.config)
    loop = asyncio.get_running_loop()
    transport, _ = await loop.create_datagram_endpoint(lambda: UDPProtocol(runtime), local_addr=(args.bind, args.port))
    if args.hardware and not args.setup and config.get('imu_axes'):
        from .imu import Reader
        runtime.imu = Reader(config['imu_axes'])
        runtime.imu.start()

    print(f'ME193 {"HARDWARE" if args.hardware else "DRY RUN"} listening on {args.bind}:{args.port}', flush=True)
    try:
        await run_control_loop(runtime)
    finally:
        runtime.stop()
        if runtime.imu:
            runtime.imu.done.set()
        hardware.close()
        transport.close()


def main():
    parser = argparse.ArgumentParser(description='ME193 robot service (dry run by default)')
    parser.add_argument('--config', default='configs/robot.json')
    parser.add_argument('--gaits', default='gaits')
    parser.add_argument('--bind', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=19300)
    parser.add_argument('--hardware', action='store_true')
    parser.add_argument('--setup', action='store_true', help='Disarmed motor discovery and calibration wizard mode')
    args = parser.parse_args()
    try:
        asyncio.run(serve(args))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()

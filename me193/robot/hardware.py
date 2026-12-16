"""Replaceable actuator backend; all public positions are radians."""
import math
from contextlib import contextmanager

try:
    import termios
except ImportError:  # Windows
    SERIAL_ERRORS = (OSError,)
else:
    # On a hung-up Linux tty, tcflush raises termios.error, not OSError.
    SERIAL_ERRORS = (OSError, termios.error)


class ServoBusFault(RuntimeError):
    """The active serial session failed. Never replay the failed command."""


class ReaddressUncertain(RuntimeError):
    """An ID write may have happened, but its final bus state is unverified."""


def servo_id(value):
    if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 253:
        raise ValueError('Servo ID must be an integer in 0..253')
    return value


# Inverted arm frame, degrees relative to each calibrated joint center.
ARM_DEFAULTS = {'arm_l':(-90,70), 'arm_r':(-90,90)}


def arm_limits_deg(config):
    if 'arm_limits_deg' not in config:
        # Preserve tighter limits from the former shared slider.
        cap = config.get('arm_limit_deg',90)
        if type(cap) is not int or not 1 <= cap <= 90:
            raise ValueError('Invalid saved arm travel')
        return {name:[max(-cap,low),min(cap,high)] for name,(low,high) in ARM_DEFAULTS.items()}
    limits = config['arm_limits_deg']
    if not isinstance(limits,dict) or set(limits) != set(ARM_DEFAULTS):
        raise ValueError('Supply both shoulder and elbow limits')
    for name,pair in limits.items():
        if (not isinstance(pair,list) or len(pair)!=2 or any(type(v) is not int for v in pair)
                or not -90 <= pair[0] <= 0 <= pair[1] <= 90):
            raise ValueError(f'{name}: limits must include center and stay within +/-90 degrees')
    return {name:list(pair) for name,pair in limits.items()}


def motion_limits(config, name):
    joint = config['joints'][name]
    low, high = joint['min_rad'], joint['max_rad']
    if name in config.get('arm_joints', ()) or name in ('arm_l','arm_r'):
        lower,upper = arm_limits_deg(config).get(name,(-90,90))
        low, high = max(low,math.radians(lower)), min(high,math.radians(upper))
        if low > high:
            raise ValueError(f'{name}: arm travel does not overlap calibrated range')
    return low, high


def validate_config(config, allow_duplicate_ids=False):
    arm_limits_deg(config)
    ids = []
    for name, joint in config['joints'].items():
        servo_id = joint['id']
        if isinstance(servo_id, bool) or not isinstance(servo_id, int) or not 0 <= servo_id <= 253:
            raise ValueError(f'{name}: invalid servo ID')
        ids.append(servo_id)
        for key in ('zero_deg', 'direction', 'min_rad', 'max_rad'):
            value = joint[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'{name}: invalid {key}')
        if joint['direction'] not in (-1, 1) or joint['min_rad'] >= joint['max_rad']:
            raise ValueError(f'{name}: invalid direction or joint limits')
        for value in (joint['min_rad'], joint['max_rad']):
            angle = joint['zero_deg'] + joint['direction'] * math.degrees(value)
            if not 0 <= angle <= 240:
                raise ValueError(f'{name}: calibrated limit maps outside servo travel 0..240 degrees')
    if not allow_duplicate_ids and len(ids) != len(set(ids)):
        raise ValueError('Servo IDs must be unique')
    pins = [config['gpio'][name] for name in ('pump', 'valve')]
    if pins[0] == pins[1] or any(isinstance(pin, bool) or not isinstance(pin, int) or not 2 <= pin <= 27 for pin in pins):
        raise ValueError('Pump and valve must use distinct BCM GPIO pins in 2..27')


class DryRunHardware:
    bus_ready = True

    def __init__(self, config):
        self.config = config
        self.positions = {name: 0.0 for name in config['joints']}
        self.outputs = {'pump': False, 'valve': False}
        self.armed = False
        # Independent simulated bus, so changing a logical mapping does not invent motors.
        initial = config.get('dry_run_servos')
        self.bus = ({int(key): float(angle) for key, angle in initial.items()} if initial is not None
                    else {j['id']: float(j['zero_deg']) for j in config['joints'].values()})

    def arm(self):
        self.armed = True

    def move(self, positions, duration_ms=50):
        if not self.armed:
            raise ValueError('Actuators are disarmed')
        checked = {}
        for name, value in positions.items():
            joint = self.config['joints'][name]
            value = float(value)
            low, high = motion_limits(self.config,name)
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f'{name}: target outside configured joint limits')
            checked[name] = value
        self.positions.update(checked)
        for name, value in checked.items():
            joint = self.config['joints'][name]
            self.bus[joint['id']] = joint['zero_deg']+joint['direction']*math.degrees(value)

    def read_physical_angle(self, name):
        """Read the independent simulated bus, not the last logical target."""
        return self.bus[self.config['joints'][name]['id']]

    def torque_enabled(self, name):
        return self.armed

    def output(self, name, enabled):
        if enabled and not self.armed:
            raise ValueError('Actuators are disarmed')
        self.outputs[name] = bool(enabled)

    def stop(self):
        self.outputs = {'pump': False, 'valve': False}
        self.armed = False

    def close(self):
        self.stop()

    def scan(self, max_id):
        return [{'id': key, 'angle_deg': angle} for key, angle in sorted(self.bus.items()) if key <= max_id]

    def identify(self, servo_id, delta_deg):
        if servo_id not in self.bus:
            raise ValueError('Servo does not respond; scan again')
        target = self.bus[servo_id] + delta_deg
        if not 0 <= target <= 240:
            raise ValueError('Identify move would exceed servo travel')
        self.bus[servo_id] = target
        return {'id': servo_id, 'angle_deg': target, 'dry_run': True}

    def readdress(self, old_id, new_id):
        servo_id(old_id)
        servo_id(new_id)
        if old_id == new_id:
            raise ValueError('Choose a different target ID')
        if old_id not in self.bus:
            raise ValueError('Source servo does not respond; scan again')
        if new_id in self.bus:
            raise ValueError('Target ID is already occupied; choose an unused temporary ID')
        self.bus[new_id] = self.bus.pop(old_id)
        return {'old_id': old_id, 'new_id': new_id, 'status': 'verified', 'angle_deg': self.bus[new_id], 'dry_run': True}


class LX16Hardware(DryRunHardware):
    def torque_enabled(self, name):
        return self.servos[name].is_torque_enabled(poll_hardware=True)

    def __init__(self, config, setup=False):
        validate_config(config, allow_duplicate_ids=setup)
        if not setup and config.get('model_id') in {'me193-cad-v1','me193-cad-passive-v2','me193-cad-bracket-v3'}:
            raise ValueError('This historical CAD profile omits verified mechanical constraints. Commission the current knee-clearance profile before hardware operation; setup mode remains available.')
        if not setup and not config.get('calibrated', False):
            raise ValueError('Hardware requires calibrated=true after measuring every servo limit and direction')
        super().__init__(config)
        from lx16a import LX16A, ServoTimeoutError, ServoChecksumError
        from gpiozero import OutputDevice
        self._driver = LX16A
        self._bus_errors = SERIAL_ERRORS + (ServoTimeoutError, ServoChecksumError)
        self._port = config.get('serial_port', '/dev/ttyUSB0')
        self.bus_ready = False
        self._retry_at = 0.
        self._joint_names = tuple(config['joints'])
        if not setup and not self._joint_names:
            raise ValueError('Hardware requires at least one configured servo')
        self._last_error = None
        self.servos = {}
        self.pins = {}
        try:
            for name in ('pump', 'valve'):
                # Pi LOW means ON with the user's sinking-input wiring; HIGH means OFF.
                # Board input polarity is separate. Keep 5 V off Pi GPIO through an interface.
                self.pins[name] = OutputDevice(config['gpio'][name], active_high=False, initial_value=False)
            if setup:
                # Setup intentionally allows missing and unassigned servos.
                LX16A.initialize(self._port, timeout=0.05)
                self.bus_ready = True
                return
            import sys
            from me193.leg_coordinates import MODEL_ID
            if sys.platform.startswith('linux') and config.get('model_id') == MODEL_ID:
                from .leg_tracking import LegTracking
                self.tracking = LegTracking(None, config['joints'])
        except Exception:
            self.close()
            raise

    def _disconnect(self):
        self.bus_ready = False
        self.servos.clear()
        if hasattr(self, 'tracking'):
            self.tracking.reset()
            self.tracking.port = None
        try:
            self._driver.close()
        except SERIAL_ERRORS:
            pass  # The driver detached this descriptor before attempting close.

    def _position(self, name):
        joint = self.config['joints'][name]
        angle = self.servos[name].get_physical_angle()
        return math.radians(angle - joint['zero_deg']) / joint['direction']

    def poll_bus(self, now):
        """Bring up at most one joint per disarmed tick on the serial owner."""
        if self.armed or self.bus_ready or now < self._retry_at:
            return
        try:
            if not self.servos:
                self._driver.initialize(self._port, timeout=0.05)
                self._measured = {}
            name = self._joint_names[len(self.servos)]
            servo = self._driver(self.config['joints'][name]['id'], disable_torque=True)
            self.servos[name] = servo
            servo.servo_mode()
            self._measured[name] = self._position(name)
        except self._bus_errors as exc:
            self._disconnect()
            self._retry_at = now + 2.
            if str(exc) != self._last_error:
                print(f'BusLinker waiting on {self._port}: {exc}. Retrying every 2 seconds.', flush=True)
                self._last_error = str(exc)
            return
        if len(self.servos) == len(self._joint_names):
            self.positions.update(self._measured)
            if hasattr(self, 'tracking'):
                self.tracking.port = self._driver._controller
            self._last_error = None
            self.bus_ready = True
            print(f'BusLinker ready on {self._port}, {len(self.servos)} servos, disarmed.', flush=True)

    @contextmanager
    def _bus_io(self):
        try:
            yield
        except self._bus_errors as exc:
            self.stop()
            self._disconnect()
            print(f'BusLinker disconnected: {exc}', flush=True)
            raise ServoBusFault('BusLinker disconnected. Check servo power. Reconnecting disarmed.') from exc

    def arm(self):
        if not self.bus_ready or not self.servos:
            raise ValueError('Waiting for BusLinker and servo power. Try Arm again when ready.')
        with self._bus_io():
            # A USB adapter can accept writes while the servo rail is off.
            # Confirm replies from every joint before enabling any torque.
            if not self.armed:
                self._driver._controller.reset_input_buffer()
                self.positions.update({name: self._position(name) for name in self.servos})
            for servo in self.servos.values():
                servo.enable_torque()
        super().arm()

    def read_physical_angle(self, name):
        with self._bus_io():
            if hasattr(self,'tracking'):
                # Exclude a late watchdog reply from an explicit calibration read.
                self.tracking.port.reset_input_buffer()
            return self.servos[name].get_physical_angle()

    def scan(self, max_id):
        from lx16a import LX16A
        found = []
        for servo_id in range(0, max_id + 1):
            try:
                servo = LX16A(servo_id, disable_torque=True)
                found.append({'id': servo_id, 'angle_deg': servo.get_physical_angle()})
            except Exception:
                continue
        return found

    @staticmethod
    def probe_id(address):
        from lx16a import LX16A, ServoTimeoutError
        # The driver's constructor performs unrelated reads and torque commands.
        # ID_READ needs only _id and leaves torque and motion unchanged.
        probe = LX16A.__new__(LX16A)
        probe._id = address
        try:
            actual = probe.get_id(poll_hardware=True)
        except ServoTimeoutError:
            return False
        if actual != address:
            raise ValueError('Unexpected ID response; bus state is ambiguous, inspect wiring and rescan')
        return True

    def readdress(self, old_id, new_id):
        from lx16a import LX16A
        import time
        servo_id(old_id)
        servo_id(new_id)
        if old_id == new_id:
            raise ValueError('Choose a different target ID')
        if not self.probe_id(old_id):
            raise ValueError('Source servo does not respond; scan again')
        # Probe the actual bus, including IDs outside the user's last scan range.
        if self.probe_id(new_id) or self.probe_id(new_id):
            raise ValueError('Target ID is already occupied; choose an unused temporary ID')
        motor = LX16A(old_id, disable_torque=True)
        try:
            motor.set_id(new_id)
            time.sleep(0.05)
            if not self.probe_id(new_id) or self.probe_id(old_id):
                raise RuntimeError('New ID missing or old ID still responds')
            angle = motor.get_physical_angle()
        except Exception as exc:
            raise ReaddressUncertain(f'ID write outcome uncertain: {exc}. Rescan before any further assignment or ID write.') from exc
        return {'old_id': old_id, 'new_id': new_id, 'status': 'verified', 'angle_deg': angle, 'dry_run': False}

    def identify(self, servo_id, delta_deg):
        from lx16a import LX16A
        import time
        servo = LX16A(servo_id, disable_torque=True)
        start = servo.get_physical_angle()
        target = start + delta_deg
        if not 0 <= target <= 240:
            raise ValueError('Identify move would exceed servo travel')
        try:
            servo.servo_mode()
            servo.enable_torque()
            servo.move(target, time=200)
            time.sleep(0.25)
            measured = servo.get_physical_angle()
        finally:
            servo.move_stop()
            servo.disable_torque()
        return {'id': servo_id, 'angle_deg': measured, 'target_deg': target, 'status': 'verified'}

    def move(self, positions, duration_ms=50):
        # Validate all physical targets before sending any actuator command.
        for name, value in positions.items():
            joint = self.config['joints'][name]
            angle = joint['zero_deg'] + joint['direction'] * math.degrees(value)
            if not math.isfinite(angle) or not 0 <= angle <= 240:
                raise ValueError(f'{name}: physical servo angle outside 0..240 degrees')
        super().move(positions)
        with self._bus_io():
            for name, value in positions.items():
                joint = self.config['joints'][name]
                angle = joint['zero_deg'] + joint['direction'] * math.degrees(value)
                self.servos[name].move(angle, time=max(1,min(30000,int(duration_ms))))

    def output(self, name, enabled):
        super().output(name, enabled)
        self.pins[name].value = bool(enabled)

    def stop(self):
        # Attempt every output even if one peripheral fails.
        super().stop()
        for pin in getattr(self, 'pins', {}).values():
            try:
                pin.off()
            except Exception:
                pass
        failed = False
        for servo in getattr(self, 'servos', {}).values():
            try:
                if hasattr(self,'tracking'):
                    # move_stop() also performs a synchronous POS_READ. Only
                    # the stop packet is needed here, as all moves are absolute.
                    servo._send_packet([servo._id,3,12])
                else:
                    servo.move_stop()
            except Exception:
                failed = True
            try:
                servo.disable_torque()
            except Exception:
                failed = True

        if failed:
            self._disconnect()

    def close(self):
        self.stop()
        self._disconnect()
        for pin in getattr(self, 'pins', {}).values():
            pin.close()

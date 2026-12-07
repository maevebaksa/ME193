"""Replaceable actuator backend; all public positions are radians."""
import math


def validate_config(config):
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
    if len(ids) != len(set(ids)):
        raise ValueError('Servo IDs must be unique')
    pins = [config['gpio'][name] for name in ('pump', 'valve')]
    if pins[0] == pins[1] or any(isinstance(pin, bool) or not isinstance(pin, int) or not 2 <= pin <= 27 for pin in pins):
        raise ValueError('Pump and valve must use distinct BCM GPIO pins in 2..27')


class DryRunHardware:
    def __init__(self, config):
        self.config = config
        self.positions = {name: 0.0 for name in config['joints']}
        self.outputs = {'pump': False, 'valve': False}
        self.armed = False

    def arm(self):
        self.armed = True

    def move(self, positions):
        if not self.armed:
            raise ValueError('Actuators are disarmed')
        checked = {}
        for name, value in positions.items():
            joint = self.config['joints'][name]
            value = float(value)
            if not math.isfinite(value) or not joint['min_rad'] <= value <= joint['max_rad']:
                raise ValueError(f'{name}: target outside configured joint limits')
            checked[name] = value
        self.positions.update(checked)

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
        return [{'id': j['id'], 'angle_deg': j['zero_deg']} for j in self.config['joints'].values() if j['id'] <= max_id]

    def identify(self, servo_id, delta_deg):
        return {'id': servo_id, 'angle_deg': 120 + delta_deg, 'dry_run': True}


class LX16Hardware(DryRunHardware):
    def __init__(self, config, setup=False):
        validate_config(config)
        if not setup and not config.get('calibrated', False):
            raise ValueError('Hardware requires calibrated=true after measuring every servo limit and direction')
        super().__init__(config)
        from lx16a import LX16A
        from gpiozero import OutputDevice
        self.servos = {}
        self.pins = {}
        try:
            for name in ('pump', 'valve'):
                # High means OFF at the active-low board. Never connect 5 V to Pi GPIO.
                self.pins[name] = OutputDevice(config['gpio'][name], active_high=False, initial_value=False)
            LX16A.initialize(config.get('serial_port', '/dev/ttyUSB0'), timeout=0.05)
            for name, joint in ({} if setup else config['joints']).items():
                self.servos[name] = LX16A(joint['id'], disable_torque=True)
                self.servos[name].servo_mode()
                self.positions[name] = math.radians(self.servos[name].get_physical_angle() - joint['zero_deg']) / joint['direction']
        except Exception:
            self.close()
            raise

    def arm(self):
        for servo in self.servos.values():
            servo.enable_torque()
        super().arm()

    def scan(self, max_id):
        from lx16a import LX16A
        found = []
        for servo_id in range(1, max_id + 1):
            try:
                servo = LX16A(servo_id, disable_torque=True)
                found.append({'id': servo_id, 'angle_deg': servo.get_physical_angle()})
            except Exception:
                continue
        return found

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
        finally:
            servo.move_stop()
            servo.disable_torque()
        return {'id': servo_id, 'angle_deg': target}

    def move(self, positions):
        # Validate all physical targets before sending any actuator command.
        for name, value in positions.items():
            joint = self.config['joints'][name]
            angle = joint['zero_deg'] + joint['direction'] * math.degrees(value)
            if not math.isfinite(angle) or not 0 <= angle <= 240:
                raise ValueError(f'{name}: physical servo angle outside 0..240 degrees')
        super().move(positions)
        for name, value in positions.items():
            joint = self.config['joints'][name]
            angle = joint['zero_deg'] + joint['direction'] * math.degrees(value)
            self.servos[name].move(angle, time=50)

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
        for servo in getattr(self, 'servos', {}).values():
            try:
                servo.move_stop()
                servo.disable_torque()
            except Exception:
                pass

    def close(self):
        self.stop()
        for pin in getattr(self, 'pins', {}).values():
            pin.close()

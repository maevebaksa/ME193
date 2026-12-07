"""Front-only shaped strokes; every mechanical convention comes from a profile.

The returned schema-1 data carries a ``paddle`` descriptor. Consumers must use
``sample_paddle`` (or the shared dispatcher), never interpret it as pure sine.
"""
import math

FRONT = ('fl', 'fr')
REAR_JOINTS = ('rl_hip', 'rl_knee', 'rr_hip', 'rr_knee')
ARM_JOINTS = ('arm_l', 'arm_r')
JOINTS = tuple(f'{leg}_{part}' for leg in ('fl', 'fr', 'rl', 'rr') for part in ('hip', 'knee')) + ARM_JOINTS

# MuJoCo sliding / torsional / rolling coefficients. Exploratory scenarios only;
# these are not measured PLA/TPE-ground friction or guaranteed low-drag feet.
FRICTION_SCENARIOS = {
    'equal_contact': {'front': [0.8, 0.005, 0.0001], 'rear': [0.8, 0.005, 0.0001]},
    'rear_sliding': {'front': [0.8, 0.005, 0.0001], 'rear': [0.25, 0.005, 0.0001]},
    'rear_low_drag': {'front': [0.8, 0.005, 0.0001], 'rear': [0.1, 0.005, 0.0001]},
}


def number(value, label, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{label} must be finite and in [{low}, {high}]')
    return float(value)


def make_paddle_gait(profile, parameters=None, mode='alternating', rear_pose=None, arm_pose=None):
    """Build portable front-only strokes from explicit neutral/sign/limit data.

    ``direction`` maps positive conceptual movement to each model joint frame.
    ``rear_pose``/``arm_pose`` are absolute model radians, not servo degrees.
    Positive hip stroke travels +halfstroke to -halfstroke during stance.
    Positive knee direction must lift the toe during recovery in the CAD model.
    """
    if mode not in ('alternating', 'synchronized'):
        raise ValueError('mode must be alternating or synchronized')
    p = {'frequency_hz': 0.7, 'stroke_rad': 0.35, 'lift_rad': 0.3, 'duty_factor': 0.65}
    if set(parameters or {}) - set(p):
        raise ValueError('Unknown paddle parameter')
    p.update(parameters or {})
    number(p['frequency_hz'], 'frequency_hz', 0.05, 5)
    number(p['stroke_rad'], 'stroke_rad', 0.001, math.pi)
    number(p['lift_rad'], 'lift_rad', 0, math.pi)
    number(p['duty_factor'], 'duty_factor', 0.2, 0.85)
    if set(profile['joints']) != set(JOINTS):
        raise ValueError('Paddle profile must explicitly describe exactly eight leg and two arm joints')
    rear_pose, arm_pose = dict(rear_pose or {}), dict(arm_pose or {})
    if set(rear_pose) - set(REAR_JOINTS) or set(arm_pose) - set(ARM_JOINTS):
        raise ValueError('Support/arm pose contains joints outside its group')
    joints, legs, limits = {}, {}, {}
    for name in JOINTS:
        spec = profile['joints'][name]
        low = number(spec['min_rad'], name+' minimum', -math.pi, math.pi)
        high = number(spec['max_rad'], name+' maximum', -math.pi, math.pi)
        if low >= high:
            raise ValueError(name+' limits must increase')
        neutral = number(spec['neutral_rad'], name+' neutral', low, high)
        direction = number(spec['direction'], name+' direction', -1, 1)
        if direction not in (-1, 1):
            raise ValueError('Joint direction must be +/-1')
        limits[name] = [low, high]
        pose = rear_pose.get(name, arm_pose.get(name, neutral))
        number(pose, name+' fixed pose', low, high)
        joints[name] = {'offset_rad': pose, 'amplitude_rad': 0., 'phase_rad': 0.}
    for leg, phase in zip(FRONT, (0., 0.5 if mode == 'alternating' else 0.)):
        hip, knee = leg+'_hip', leg+'_knee'
        hs, ks = profile['joints'][hip], profile['joints'][knee]
        joints[hip] = {'offset_rad': hs['neutral_rad'], 'amplitude_rad': p['stroke_rad']/2, 'phase_rad': 0.}
        joints[knee] = {'offset_rad': ks['neutral_rad'] + ks['direction']*p['lift_rad']/2,
                        'amplitude_rad': p['lift_rad']/2, 'phase_rad': 0.}
        legs[leg] = {'hip': hip, 'knee': knee, 'phase_cycles': phase,
                     'hip_direction': hs['direction'], 'knee_direction': ks['direction'],
                     'hip_neutral_rad': hs['neutral_rad'], 'knee_contact_rad': ks['neutral_rad']}
    gait = {'schema_version': 1, 'id': 'doggy-paddle-'+mode, 'name': 'Front paddle · '+mode,
            'model_id': profile['model_id'], 'frequency_hz': p['frequency_hz'], 'joints': joints,
            'paddle': {'version': 1, 'mode': mode, 'duty_factor': p['duty_factor'],
                       'stroke_rad': p['stroke_rad'], 'lift_rad': p['lift_rad'], 'legs': legs,
                       'joint_limits_rad': limits,
                       'fixed_joints': {name: joints[name]['offset_rad'] for name in REAR_JOINTS + ARM_JOINTS}}}
    from me193.shared import validate_gait
    validate_paddle(gait)
    return validate_gait(gait)


def validate_paddle(gait):
    """Validate shaped data and its conservative bounds used by robot safety checks."""
    data = gait['paddle']
    if not isinstance(data, dict) or data.get('version') != 1 or data.get('mode') not in ('alternating', 'synchronized'):
        raise ValueError('Unsupported paddle descriptor')
    number(data['duty_factor'], 'duty_factor', 0.2, 0.85)
    stroke = number(data['stroke_rad'], 'stroke_rad', 0.001, math.pi)
    lift = number(data['lift_rad'], 'lift_rad', 0, math.pi)
    number(gait['frequency_hz'], 'frequency_hz', 0.05, 5)
    if set(gait['joints']) != set(JOINTS) or set(data['joint_limits_rad']) != set(JOINTS):
        raise ValueError('Paddle joint map is incomplete')
    if set(data['legs']) != set(FRONT) or set(data['fixed_joints']) != set(REAR_JOINTS + ARM_JOINTS):
        raise ValueError('Only the front legs can paddle; rear and arm joints must be fixed')
    for index, leg in enumerate(FRONT):
        entry = data['legs'][leg]
        if entry['hip'] != leg+'_hip' or entry['knee'] != leg+'_knee':
            raise ValueError('Paddle leg references invalid joints')
        expected_phase = .5 if index == 1 and data['mode'] == 'alternating' else 0.
        if entry['phase_cycles'] != expected_phase:
            raise ValueError('Paddle leg phase does not match selected mode')
        for key in ('hip_direction', 'knee_direction'):
            if isinstance(entry[key], bool) or entry[key] not in (-1, 1):
                raise ValueError('Invalid paddle joint direction')
        hip = gait['joints'][entry['hip']]
        knee = gait['joints'][entry['knee']]
        if not math.isclose(hip['offset_rad'], entry['hip_neutral_rad']) or not math.isclose(hip['amplitude_rad'], stroke/2):
            raise ValueError('Paddle hip bounds do not match trajectory')
        if not math.isclose(knee['offset_rad'], entry['knee_contact_rad']+entry['knee_direction']*lift/2) or not math.isclose(knee['amplitude_rad'], lift/2):
            raise ValueError('Paddle knee bounds do not match trajectory')
    for name in JOINTS:
        bounds = data['joint_limits_rad'][name]
        if not isinstance(bounds, list) or len(bounds) != 2:
            raise ValueError('Joint limits must contain lower and upper radians')
        low = number(bounds[0], name+' minimum', -math.pi, math.pi)
        high = number(bounds[1], name+' maximum', -math.pi, math.pi)
        wave = gait['joints'][name]
        center = number(wave['offset_rad'], name+' center', -math.pi, math.pi)
        amplitude = number(wave['amplitude_rad'], name+' amplitude', 0, math.pi)
        if low >= high or center-amplitude < low-1e-12 or center+amplitude > high+1e-12:
            raise ValueError(name+' paddle trajectory exceeds model limits')
        if name in data['fixed_joints']:
            position = number(data['fixed_joints'][name], name+' fixed pose', low, high)
            if amplitude != 0 or position != center:
                raise ValueError('Rear and arm joints must remain constant')
    return gait


def _smooth(u):
    return u*u*(3-2*u)


def sample_paddle(gait, t, command='forward'):
    """C1-continuous joint targets; reversing a stroke reverses its time direction."""
    number(t, 'time', -1e12, 1e12)
    if command not in ('forward', 'backward', 'left', 'right'):
        raise ValueError('Unknown paddle movement command')
    data = gait['paddle']
    positions = dict(data['fixed_joints'])
    duty = data['duty_factor']
    for leg, entry in data['legs'].items():
        reverse = command == 'backward' or (command == 'left' and leg == 'fl') or (command == 'right' and leg == 'fr')
        phase = ((-1 if reverse else 1)*t*gait['frequency_hz'] + entry['phase_cycles']) % 1
        if phase < duty:
            sweep = 1-2*_smooth(phase/duty)
            bend = 0.
        else:
            recovery = (phase-duty)/(1-duty)
            sweep = -1+2*_smooth(recovery)
            bend = math.sin(math.pi*recovery)**2
        positions[entry['hip']] = entry['hip_neutral_rad'] + entry['hip_direction']*data['stroke_rad']/2*sweep
        positions[entry['knee']] = entry['knee_contact_rad'] + entry['knee_direction']*data['lift_rad']*bend
    return positions


def speed_bounds(gait):
    """Analytical maximum target speeds, rad/s; not achieved motor speed."""
    data = gait['paddle']
    frequency, duty = gait['frequency_hz'], data['duty_factor']
    bounds = {name: 0. for name in JOINTS}
    for entry in data['legs'].values():
        bounds[entry['hip']] = 1.5*data['stroke_rad']*frequency/min(duty, 1-duty)
        bounds[entry['knee']] = math.pi*data['lift_rad']*frequency/(1-duty)
    return bounds

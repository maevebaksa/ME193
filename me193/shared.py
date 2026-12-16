"""Portable, data-only gait contract. All joint coordinates are radians."""
import copy
import math
import re

# Tens digit identifies limb; units digit identifies proximal/distal joint.
LOGICAL_SERVO_IDS = {'fl_hip':11, 'fl_knee':12, 'fr_hip':21, 'fr_knee':22,
                    'rl_hip':31, 'rl_knee':32, 'rr_hip':41, 'rr_knee':42,
                    'arm_l':51, 'arm_r':52}
LEG_JOINTS = tuple(name for name in LOGICAL_SERVO_IDS if name.endswith(('_hip', '_knee')))

def finite(value, name, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} must be finite and in [{low}, {high}]")
    return float(value)

def validate_gait(gait):
    if not isinstance(gait, dict) or gait.get('schema_version') != 1:
        raise ValueError('Expected gait schema_version 1')
    for key in ('id', 'model_id'):
        if not isinstance(gait.get(key), str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,80}', gait[key]):
            raise ValueError(f'Invalid {key}')
    if not isinstance(gait.get('name'), str) or not 1 <= len(gait['name']) <= 120:
        raise ValueError('Invalid gait name')
    finite(gait.get('frequency_hz'), 'frequency_hz', 0.05, 5)
    metadata=gait.get('metadata',{})
    if not isinstance(metadata,dict):raise ValueError('Gait metadata must be an object')
    if 'allow_turning' in metadata and not isinstance(metadata['allow_turning'],bool):
        raise ValueError('allow_turning must be boolean')
    if 'target_slew_rad_s' in metadata:
        finite(metadata['target_slew_rad_s'],'target_slew_rad_s',.05,5.)
        if 'trajectory' not in gait and 'paddle' not in gait:
            raise ValueError('Declared target slew requires a trajectory or paddle gait')
    joints = gait.get('joints')
    if not isinstance(joints, dict) or not 1 <= len(joints) <= 64:
        raise ValueError('Expected 1–64 joints')
    for name, spec in joints.items():
        if not re.fullmatch(r'[A-Za-z0-9_]{1,64}', name) or not isinstance(spec, dict):
            raise ValueError('Invalid joint')
        finite(spec.get('offset_rad'), name+' offset', -math.pi, math.pi)
        finite(spec.get('amplitude_rad'), name+' amplitude', 0, math.pi)
        finite(spec.get('phase_rad'), name+' phase', -100*math.pi, 100*math.pi)
    if 'paddle' in gait:
        from me193.sim.paddle import validate_paddle
        validate_paddle(gait)
    if 'trajectory' in gait:
        from me193.trajectory import validate_trajectory
        validate_trajectory(gait)
    return copy.deepcopy(gait)

def sample_gait(gait, t, command='forward'):
    """Turns reverse the inside legs; exact turning calibration is robot-specific."""
    if 'paddle' in gait:
        from me193.sim.paddle import sample_paddle
        return sample_paddle(gait,t,command)
    if 'trajectory' in gait:
        from me193.trajectory import sample_trajectory
        return sample_trajectory(gait,t,command)
    result = {}
    for name, spec in gait['joints'].items():
        sign = -1 if command == 'backward' else 1
        if (command == 'left' and name.startswith(('fl_', 'rl_'))) or (command == 'right' and name.startswith(('fr_', 'rr_'))):
            sign = -1
        result[name] = spec['offset_rad'] + spec['amplitude_rad'] * math.sin(sign*2*math.pi*gait['frequency_hz']*t + spec['phase_rad'])
    return result

"""Hand-written sinusoidal reference in explicit CAD joint coordinates."""
import math
from me193.shared import validate_gait
from .paddle import JOINTS, FRONT, make_paddle_gait


def make_cad_sine(profile, frequency_hz=.45, hip_amplitude=.15, knee_amplitude=.12,
                  mode='alternating', rear_pose=None, arm_pose=None):
    """Front legs only; the rear and arms retain the same support pose as paddle."""
    # Reuse the profile and extremum validation, but emit no shaped descriptor.
    reference = make_paddle_gait(profile, {'frequency_hz':frequency_hz,
        'stroke_rad':hip_amplitude*2,'lift_rad':knee_amplitude*2}, mode, rear_pose, arm_pose)
    joints = reference['joints']
    for index, leg in enumerate(FRONT):
        phase = math.pi if index == 1 and mode == 'alternating' else 0.
        hip = profile['joints'][leg+'_hip']
        knee = profile['joints'][leg+'_knee']
        # Hip starts at one stroke endpoint. Knee follows a quadrature sinusoid.
        joints[leg+'_hip']['phase_rad'] = phase + math.pi/2 + (math.pi if hip['direction'] < 0 else 0)
        joints[leg+'_knee']['phase_rad'] = phase + (math.pi if knee['direction'] < 0 else 0)
    return validate_gait({'schema_version':1,'id':'cad-sine-'+mode,
        'name':'CAD hand-coded front sinusoid '+mode,'model_id':profile['model_id'],
        'frequency_hz':frequency_hz,'joints':joints,
        'metadata':{'pattern':'sinusoidal_front_only','hardware_validated':False,
                    'rear_support':'fixed profile/explicit pose','source':'hand-coded reference'}})

"""Experimental alternating front pads and fixed low-friction rear skids."""
import json
import math
from pathlib import Path

from me193.leg_coordinates import MODEL_ID, planar_ik
from me193.shared import validate_gait

PERIOD = 1.2
DEPTH = 247
LIFT = 32
STRIDE = 56  # nominal mm per cycle before slip


def pose(phase):
    q = dict(arm_l=0., arm_r=0.)
    for leg in ('rl', 'rr'):
        q[leg+'_hip'], q[leg+'_knee'] = planar_ik(.045, DEPTH/1000)
    for leg, start in (('fl', 0.), ('fr', .5)):
        t = (phase - start) % 1
        u = min(1., t/.36)
        # Lift first, then recover smoothly over the middle of the swing.
        v = min(1., max(0., (u-.36)/.52))
        recovery = v - math.sin(2*math.pi*v)/(2*math.pi)
        x = 85 + STRIDE * (recovery - t - .32)
        down = DEPTH - LIFT * math.sin(math.pi*u)**2
        q[leg+'_hip'], q[leg+'_knee'] = planar_ik(x/1000, down/1000)
    return q


def build():
    frames = [dict(phase=i/200, positions=pose(i/200)) for i in range(200)]
    joints = {}
    for name in frames[0]['positions']:
        values = [f['positions'][name] for f in frames]
        lo, hi = min(values), max(values)
        joints[name] = dict(offset_rad=(lo+hi)/2, amplitude_rad=(hi-lo)/2, phase_rad=0.)
    # Retain the catalog fingerprint precision within the UDP packet limit.
    for frame in frames:
        frame['positions'] = {n:round(q,11) for n,q in frame['positions'].items()}
    return validate_gait(dict(
        schema_version=1, id='hardware-outward120-dog-paddle', name='Dog paddle',
        model_id=MODEL_ID, frequency_hz=1/PERIOD, joints=joints,
        trajectory=dict(period_s=PERIOD, frames=frames, front_only=True),
        metadata=dict(allow_turning=False, hardware_validated=False,
                      coordinate_convention='local-outward120-v2', target_slew_rad_s=5.,
                      swing_order=['fl', 'fr'], stride_mm=STRIDE, stance_mm=DEPTH,
                      front_lift_mm=LIFT, rear_lift_mm=0)))


if __name__ == '__main__':
    path = Path(__file__).resolve().parents[1]/'gaits/forward120/dog-paddle.json'
    path.write_text(json.dumps(build(), indent=2)+'\n', encoding='utf8', newline='\n')

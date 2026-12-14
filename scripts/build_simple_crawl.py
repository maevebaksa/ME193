"""Hand-coded fixed-tip crawl. Regenerate with python -m scripts.build_simple_crawl."""
import json
import math
from pathlib import Path

from me193.leg_coordinates import MODEL_ID, outward_sign, planar_ik
from me193.shared import validate_gait

ORDER = ('rl', 'fl', 'rr', 'fr')
STEP_MM = 32
LIFT_MM = 10
DEPTH_MM = 247
OUTWARD_MM = 90
PERIOD_S = 2.0


def smooth(u):
    u = min(1., max(0., u))
    return u*u*(3-2*u)


def pose(phase):
    slot, u = divmod(4 * (phase % 1), 1)
    # Lift, advance, lower, settle. Only then advance the body by 1/4 step.
    lift = LIFT_MM * (smooth(u/.2) - smooth((u-.45)/.2))
    advance = STEP_MM * smooth((u-.15)/.35)
    shift = STEP_MM/4 * smooth((u-.70)/.30)
    positions = dict(arm_l=0., arm_r=0.)
    for i, leg in enumerate(ORDER):
        # Stagger the planted feet by how many body shifts remain before swing.
        x = STEP_MM * (((i-slot) % 4)/4 - .5) - shift
        down = DEPTH_MM
        if i == slot:
            x += advance
            down -= lift
        outward = OUTWARD_MM + outward_sign(leg)*x
        positions[leg+'_hip'], positions[leg+'_knee'] = planar_ik(outward/1000, down/1000)
    return positions


def build():
    frames = [dict(phase=i/160, positions=pose(i/160)) for i in range(160)]
    joints = {}
    for name in frames[0]['positions']:
        values = [f['positions'][name] for f in frames]
        lo, hi = min(values), max(values)
        joints[name] = dict(offset_rad=(lo+hi)/2, amplitude_rad=(hi-lo)/2, phase_rad=0.)
    return validate_gait(dict(
        schema_version=1, id='hardware-outward120-simple-crawl', name='Simple crawl',
        model_id=MODEL_ID, frequency_hz=1/PERIOD_S, joints=joints,
        trajectory=dict(period_s=PERIOD_S, frames=frames, front_only=False),
        metadata=dict(allow_turning=False, hardware_validated=False,
                      coordinate_convention='local-outward120-v2', target_slew_rad_s=5.,
                      swing_order=list(ORDER), step_mm=STEP_MM, lift_mm=LIFT_MM,
                      stance_mm=DEPTH_MM, center_outward_mm=OUTWARD_MM)))


if __name__ == '__main__':
    path = Path(__file__).resolve().parents[1]/'gaits/forward120/simple-crawl.json'
    path.write_text(json.dumps(build(), indent=2)+'\n', encoding='utf8', newline='\n')

"""Build straight gait 06 and retain the original reference for banked turns."""
import copy
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from me193.leg_coordinates import MODEL_ID, planar_fk, planar_ik
from me193.shared import validate_gait


def original_trot(repo=ROOT):
    repo = Path(repo)
    source = json.loads((repo/'gaits/forward120/four-leg-fast.json').read_text())
    timing = json.loads((repo/'gaits/cad-clearance/four-leg-fast.json').read_text())['metadata']
    if source['model_id'] != MODEL_ID:
        raise ValueError('Requires local-outward coordinates')
    gait = copy.deepcopy(source)
    gait['id'] = 'hardware-outward120-four-leg-high-clearance'
    gait['name'] = 'Four-leg high clearance (+20 mm lift, slower)'
    gait['frequency_hz'] *= .8
    gait['trajectory']['period_s'] = 1/gait['frequency_hz']
    for frame in gait['trajectory']['frames']:
        for leg, phase in timing['leg_phase_cycles'].items():
            cycle = (frame['phase']+phase)%1
            if cycle <= timing['duty_factor']:
                continue
            u = (cycle-timing['duty_factor'])/(1-timing['duty_factor'])
            q = frame['positions']
            x, down = planar_fk(q[leg+'_hip'], q[leg+'_knee'])
            # Smooth added lift, zero displacement and velocity at touchdown/liftoff.
            h, k = planar_ik(x, down-.020*math.sin(math.pi*u)**2)
            if abs(h)>math.radians(120) or not 0<=k<=math.radians(120):
                raise ValueError('Higher lift exceeds electrical travel')
            q[leg+'_hip'], q[leg+'_knee'] = h, k
    for name in gait['joints']:
        values = [frame['positions'][name] for frame in gait['trajectory']['frames']]
        lo, hi = min(values), max(values)
        gait['joints'][name] = dict(offset_rad=(lo+hi)/2, amplitude_rad=(hi-lo)/2, phase_rad=0.)
    gait['metadata'].update(source_gait_id=source['id'], additional_pin_lift_m=.020,
        frequency_scale=.8, hardware_validated=False,
        verification='Kinematic test variant only. Passive foot angle, sole clearance and balance are not guaranteed.')
    return validate_gait(gait)


def build(repo=ROOT):
    gait = original_trot(repo)
    timing = json.loads((Path(repo)/'gaits/cad-clearance/four-leg-fast.json').read_text())['metadata']
    duty = timing['duty_factor']
    gait['name'] = 'Supported straight trot'
    meta = gait['metadata']
    del meta['additional_pin_lift_m']
    meta.update(lift_scale=.32, stride_scale=.8, rear_support_mm=2, support_delay_cycles=.13,
                support_duration_cycles=.25, reference_depth_mm=244,
                verification='Fixed-tip simulation only. Phase-based extension, no contact sensing.')
    frames = gait['trajectory']['frames']
    for frame in frames:
        p = frame['positions']
        for leg in timing['leg_phase_cycles']:
            hip, knee = leg+'_hip', leg+'_knee'
            x, down = planar_fk(p[hip], p[knee])
            # Scale both sides identically toward a taller neutral pose.
            x = .09 + meta['stride_scale']*(x-.09)
            reference = meta['reference_depth_mm'] / 1000
            down = reference + (down-reference)*meta['lift_scale']
            if leg in ('rl', 'rr'):
                other = 'rl' if leg == 'rr' else 'rr'
                opposite = (frame['phase'] + timing['leg_phase_cycles'][other]) % 1
                u = (opposite-duty-meta['support_delay_cycles']) / meta['support_duration_cycles']
                if 0 < u < 1:
                    down += .001*meta['rear_support_mm']*math.sin(math.pi*u)**2
            p[hip], p[knee] = planar_ik(x, down)
    for name, joint in gait['joints'].items():
        values = [f['positions'][name] for f in frames]
        joint.update(offset_rad=(min(values)+max(values))/2,
                     amplitude_rad=(max(values)-min(values))/2)
    return validate_gait(gait)


if __name__ == '__main__':
    path = ROOT/'gaits/forward120/four-leg-high-clearance.json'
    path.write_text(json.dumps(build(), indent=2)+'\n', encoding='utf-8', newline='\n')
    print(path)

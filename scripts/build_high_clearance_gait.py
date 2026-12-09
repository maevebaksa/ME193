"""Create an opt-in higher pin-clearance variant; never commands hardware."""
import copy
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from me193.leg_coordinates import MODEL_ID, planar_fk, planar_ik
from me193.shared import validate_gait


def build(repo=ROOT):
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


if __name__ == '__main__':
    path = ROOT/'gaits/forward120/four-leg-high-clearance.json'
    path.write_text(json.dumps(build(), indent=2)+'\n', encoding='utf-8', newline='\n')
    print(path)

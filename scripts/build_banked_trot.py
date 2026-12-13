"""Build left and right banking arcs from 06's normalized foot paths."""
import json
from math import pi, sin
from pathlib import Path

from me193.leg_coordinates import planar_fk, planar_ik
from me193.shared import validate_gait
from scripts.build_high_clearance_gait import original_trot

DIRECTORY = Path(__file__).resolve().parents[1] / 'gaits/forward120'


def bank(direction):
    if direction not in ('left', 'right'):
        raise ValueError('Unknown turn direction')
    # Keep 11/12 independent of the straight gait's support corrections.
    gait = original_trot()
    meta = gait['metadata']
    del meta['additional_pin_lift_m'], meta['frequency_scale']
    meta.update(source_gait_id=gait['id'], bank_direction=direction,
                extension_mm=3, lift_mm=10, stance_mm=244,
                verification='Fixed-tip simulation only. Forward input follows the named arc.')
    gait.update(id='hardware-outward120-bank-' + direction, name='Bank ' + direction)
    frames = gait['trajectory']['frames']
    for leg in ('fl', 'fr', 'rl', 'rr'):
        hip, knee = leg + '_hip', leg + '_knee'
        points = [planar_fk(p[hip], p[knee]) for p in (f['positions'] for f in frames)]
        xs, zs = zip(*points)
        outside = leg[1] != direction[0]
        # Negative inside stride tightens the arc on planar legs.
        for frame, (x, z) in zip(frames, points):
            stride = (x - min(xs)) / (max(xs) - min(xs)) - .5
            lift = (max(zs) - z) / (max(zs) - min(zs))
            # Positive depth lengthens the outside pair. Ease back to level
            # at each support exchange, including the Trot Stand frame.
            extra = meta['extension_mm'] * sin(2*pi*frame['phase'])**2 if outside else 0
            outward = 90 + stride * 70 * (1 if outside else -.35)
            depth = meta['stance_mm'] - meta['lift_mm'] * lift + extra
            p = frame['positions']
            p[hip], p[knee] = planar_ik(.001 * outward, .001 * depth)
        for joint in (hip, knee):
            values = [f['positions'][joint] for f in frames]
            gait['joints'][joint].update(offset_rad=(max(values)+min(values))/2,
                                         amplitude_rad=(max(values)-min(values))/2)
    return validate_gait(gait)


if __name__ == '__main__':
    for side in ('left', 'right'):
        (DIRECTORY / f'bank-{side}.json').write_text(json.dumps(bank(side), indent=2)+'\n')

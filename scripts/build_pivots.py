"""Generate mirrored fixed-foot turns with four-foot support at both reversals."""
from math import cos, pi, sin
import json
from pathlib import Path

from me193.leg_coordinates import planar_ik
from me193.shared import validate_gait

DIRECTORY = Path(__file__).resolve().parents[1]/'gaits/forward120'


def pivot(direction):
    if direction not in ('left','right'):
        raise ValueError('Unknown pivot direction')
    gait=json.loads((DIRECTORY/'tall-trot.json').read_text())
    gait.update(id='hardware-outward120-pivot-'+direction,
                name='Pivot '+direction,frequency_hz=1.)
    gait['trajectory']['period_s']=1.
    frames=gait['trajectory']['frames']
    for leg in ('fl','fr','rl','rr'):
        hip,knee=leg+'_hip',leg+'_knee'
        # The front and rear joint axes use opposite outward coordinates.
        # Load one diagonal while all feet move out, the other on the return.
        first=(leg in ('fr','rl')) != (direction=='right')
        for frame in frames:
            u=frame['phase']
            v=u if first else (u+.5)%1
            lift=sin(pi*(v-.06)/.38)**2 if .06<v<.44 else 0.
            outward=70-24*cos(2*pi*u)
            p=frame['positions']
            p[hip],p[knee]=planar_ik(.001*outward,.001*(247-6*lift))
        for n in (hip,knee):
            vals=[f['positions'][n] for f in frames]
            gait['joints'][n].update(offset_rad=(min(vals)+max(vals))/2,
                                     amplitude_rad=(max(vals)-min(vals))/2)
    gait['metadata'].update(source_gait_id='hardware-outward120-tall-trot',
        pivot_direction=direction,allow_turning=True,outward_mm=[46,94],lift_mm=6,
        verification='Fixed-tip simulation only. Heading change varies with grip.')
    return validate_gait(gait)


if __name__=='__main__':
    for side in ('left','right'):
        (DIRECTORY/('pivot-'+side+'.json')).write_text(json.dumps(pivot(side),indent=2)+'\n')

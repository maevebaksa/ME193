"""Generate mirrored fixed-foot turns with four-foot support at both reversals."""
from math import cos, pi, sin
import json
from pathlib import Path

from me193.leg_coordinates import planar_ik
from me193.shared import validate_gait

DIRECTORY = Path(__file__).resolve().parents[1]/'gaits/forward120'


def pivot(direction, *, banked=False):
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
            extra=0.
            if banked:
                # Advance the sweep during lift, slowing before touchdown.
                # The opposite half-cycle repeats with the other diagonal.
                t=u % .5
                sweep=t+.08*sin(2*pi*t)
                outward=70-20*cos(2*pi*sweep)*(1 if u<.5 else -1)
                if leg[1]!=direction[0] and first!=(u<.5) and .06<t<.44:
                    extra=2*sin(pi*(t-.06)/.38)**2
            p=frame['positions']
            p[hip],p[knee]=planar_ik(.001*outward,.001*(247-6*lift+extra))
        for n in (hip,knee):
            vals=[f['positions'][n] for f in frames]
            gait['joints'][n].update(offset_rad=(min(vals)+max(vals))/2,
                                     amplitude_rad=(max(vals)-min(vals))/2)
    gait['metadata'].update(source_gait_id='hardware-outward120-tall-trot',
        pivot_direction=direction,allow_turning=True,outward_mm=[46,94],lift_mm=6,
        verification='Fixed-tip simulation only. Heading change varies with grip.')
    if banked:
        gait.update(id='hardware-outward120-banked-pivot',name='Banked pivot')
        gait['metadata'].update(mirror_pivot=True,extension_mm=2,outward_mm=[50,90])
        # Both directions must fit the declared envelope of each joint.
        for leg in ('f','r'):
            for joint in ('_hip','_knee'):
                pair=[leg+s+joint for s in 'lr']
                values=[f['positions'][n] for f in frames for n in pair]
                for n in pair:
                    gait['joints'][n].update(offset_rad=(min(values)+max(values))/2,
                                             amplitude_rad=(max(values)-min(values))/2)
    return validate_gait(gait)


if __name__=='__main__':
    (DIRECTORY/'banked-pivot.json').write_text(json.dumps(pivot('left',banked=True),indent=2)+'\n')
    for side in ('left','right'):
        (DIRECTORY/('pivot-'+side+'.json')).write_text(json.dumps(pivot(side),indent=2)+'\n')

"""Build inverted gaits without importing simulation dependencies."""
import json
import math
from pathlib import Path
from me193.leg_coordinates import MODEL_ID, outward_sign, planar_ik
from me193.shared import validate_gait


def path(t, stroke=50, lift=10, smooth=True):
    duty = .54 if smooth else .60
    if t < duty:
        return stroke*(.5-t/duty), 0.
    u = (t-duty)/(1-duty)
    if not smooth:
        return -.5*stroke*math.cos(math.pi*u), lift*math.sin(math.pi*u)**2
    # Continue the planted velocity through both ends of the arc. The
    # quintic has zero first and second derivatives at each end.
    blend = u**3*(10+u*(-15+6*u))
    x = stroke*(-.5 + (blend-(1-duty)*u)/duty)
    return x, lift*(4*u*(1-u))**3


def pose(phase, depth=285, center=60, stroke=50, lift=10, smooth=True, pivot=False):
    q = dict(arm_l=0., arm_r=0.)
    for leg in ('fl','fr','rl','rr'):
        t = (phase + (.5 if leg in ('fr','rl') else 0)) % 1
        if pivot:
            # After inversion FL is physically on the right. During left yaw
            # FL and RR retract together while FR and RL recover unloaded.
            x = outward_sign(leg)*.5*stroke*math.cos(2*math.pi*phase)
            up = lift*math.sin(math.pi*(t-.54)/.42)**2 if .54<t<.96 else 0.
        else:
            x,up = path(t,stroke,lift,smooth)
        h,k = planar_ik((center+outward_sign(leg)*x)/1000,(depth-up)/1000)
        q[leg+'_hip'],q[leg+'_knee'] = -h,-k
    return q


def build(smooth=True, *, period=.9, **shape):
    slug = 'inverted-d' if smooth else 'inverted-trot'
    frames = [dict(phase=i/90,positions=pose(i/90,smooth=smooth,**shape)) for i in range(90)]
    joints = {}
    for name in frames[0]['positions']:
        values = [f['positions'][name] for f in frames]
        lo,hi = min(values),max(values)
        joints[name] = dict(offset_rad=(lo+hi)/2,amplitude_rad=(hi-lo)/2,phase_rad=0.)
    gait = dict(schema_version=1,model_id=MODEL_ID,id='hardware-outward120-'+slug,
        name='Inverted D' if smooth else 'Inverted trot',frequency_hz=1/period,joints=joints,
        trajectory=dict(period_s=period,frames=frames,front_only=False),
        metadata=dict(allow_turning=False,hardware_validated=False,stance_mm=shape.get('depth',285),
                      inverted=True,target_slew_rad_s=5.,coordinate_convention='local-outward120-v2'))
    if shape.get('pivot'):
        gait.update(id='hardware-outward120-inverted-pivot',name='Inverted pivot')
        gait['metadata'].update(pivot_direction='left',mirror_pivot=True,allow_turning=True)
    return validate_gait(gait)


def turn():
    return build(period=.6,stroke=36,lift=6,pivot=True)


def fast():
    gait = build(period=.60, lift=8)
    gait.update(id='hardware-outward120-inverted-fast', name='Inverted fast D')
    return validate_gait(gait)


if __name__ == '__main__':
    for gait in (build(False), build(), fast(), turn()):
        filename = gait['id'].removeprefix('hardware-outward120-')+'.json'
        dest = Path(__file__).resolve().parents[1]/'gaits/forward120'/filename
        dest.write_text(json.dumps(gait,separators=(',',':'))+'\n',encoding='utf8',newline='\n')

"""Build inverted gaits without importing simulation dependencies."""
import json
import math
from pathlib import Path
from me193.leg_coordinates import MODEL_ID, outward_sign, planar_ik
from me193.shared import validate_gait


def path(t, stroke=50, lift=10, smooth=True, duty=.54):
    duty = duty if smooth else .60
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


def pose(phase, depth=285, center=60, stroke=50, lift=10, smooth=True, pivot=False, shift=0, front_cut=0, high_step=False, inside=1., duty=.54, differential=False, front_lift=0.):
    # Positive shift moves both contact paths aft in chassis coordinates.
    # Shorter front strokes reduce the drive demanded of slippery front tips.
    q = dict(arm_l=0., arm_r=0.)
    for leg in ('fl','fr','rl','rr'):
        t = (phase + (.5 if leg in ('fr','rl') else 0)) % 1
        if differential:
            x,up = path(t,stroke,lift,smooth,duty)
            if leg.endswith('r'):
                x *= -inside
        elif high_step:
            # Inverted FL/RL are on the physical right. For left yaw,
            # drive that side forward and the other side backward.
            x, up = path(t, stroke, lift)
            if t > .54:
                up = lift*math.sin(math.pi*(t-.54)/.46)**2
            if pivot and leg.endswith('r'):
                x *= -inside
        elif pivot:
            # After inversion FL is physically on the right. During left yaw
            # FL and RR retract together while FR and RL recover unloaded.
            x = outward_sign(leg)*.5*stroke*math.cos(2*math.pi*phase)
            up = lift*math.sin(math.pi*(t-.54)/.42)**2 if .54<t<.96 else 0.
        else:
            sweep = stroke-front_cut if leg[0]=='f' else stroke
            x,up = path(t,sweep,lift,smooth,duty)
        # Front lift begins at the diagonal handoff before horizontal reversal.
        if front_lift and leg.startswith('f') and t >= .5:
            up = front_lift * math.sin(math.pi*(t-.5)*2)**2
        h,k = planar_ik((center+outward_sign(leg)*(x-shift))/1000,(depth-up)/1000)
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


# The smooth D extends beyond the planted stroke near lift-off. Reserve
# 5 mm for negative foot trim plus 2 mm of IMU extension at that point.
def traction():
    gait = build(period=.6,depth=282,center=50,shift=5,stroke=64,front_cut=22,lift=8)
    gait.update(id='hardware-outward120-inverted-traction',name='Inverted traction')
    return validate_gait(gait)


def tight_turn():
    # Shorten the fore-aft footprint to reduce resistance to rotation.
    gait = build(period=.76,center=20,stroke=30,lift=4,pivot=True)
    gait.update(id='hardware-outward120-inverted-tight',name='Inverted tight pivot')
    return validate_gait(gait)


def wide():
    gait = build(period=.6,depth=280,center=54,shift=6,stroke=64,lift=10)
    gait.update(id='hardware-outward120-inverted-wide',name='Inverted wide D')
    return validate_gait(gait)


def tucked():
    # Front local center = 16 - (-32) = 48 mm, unchanged from 26.
    # Rear local center = 16 + (-32) = -16 mm, toward the arm.
    gait = build(period=.6,depth=280,center=16,shift=-32,stroke=64,lift=10)
    gait.update(id='hardware-outward120-inverted-tucked',name='Inverted rear tuck')
    gait['metadata']['retain_leg_paths'] = True
    return validate_gait(gait)


HIGH_STEPS = {
    'inverted-high': ('Inverted high D', dict(period=.78,depth=288,center=46,stroke=68,lift=16)),
    'inverted-long': ('Inverted long D', dict(period=.86,depth=286,center=51,stroke=78,lift=16)),
    'inverted-high-pivot': ('Inverted high pivot', dict(period=.86,depth=286,center=51,stroke=78,lift=16,pivot=True)),
    'inverted-arc': ('Inverted arc', dict(period=.86,depth=286,center=51,stroke=78,lift=16,pivot=True,inside=.15)),
}


def high_step_gaits():
    for slug,(name,params) in HIGH_STEPS.items():
        gait = build(high_step=True,**params)
        gait.update(id='hardware-outward120-'+slug,name=name)
        # Keep extension headroom at the outermost point of the arc.
        gait['metadata']['min_trim_mm'] = -3 if params['stroke']==68 else -2
        yield validate_gait(gait)


def demo_gaits():
    # Keep 26's depth and cadence. Shorten the footprint for yaw.
    for slug,name,params in (
        ('steady','Steady D',dict(center=54,shift=6,stroke=50,lift=6,duty=.62)),
        ('drive','Drive D',dict(center=54,shift=6,stroke=64,lift=9,duty=.62)),
        ('split','Split pivot',dict(center=36,stroke=60,lift=10,duty=.58,
                                   pivot=True,differential=True,inside=.5)),
        ('counter','Counter pivot',dict(center=36,stroke=60,lift=10,duty=.58,
                                       pivot=True,differential=True,inside=1.)),
        ('glide','Glide D',dict(center=62,shift=-2,stroke=64,lift=8,front_lift=13)),
        ('low-pivot','Low pivot',dict(center=36,stroke=64,lift=6,duty=.60,
                                     pivot=True,differential=True,inside=1.)),
        ('compact-pivot','Compact pivot',dict(center=27,stroke=64,lift=6,duty=.60,
                                             pivot=True,differential=True,inside=1.)),
        ('clear','Clear D',dict(center=62,shift=-2,stroke=64,lift=8,front_lift=16)),
        ('reach','Reach D',dict(center=54,shift=6,stroke=74,lift=13)),
        ('sweep','Sweep pivot',dict(center=40,stroke=84,lift=8,duty=.60,
                                     pivot=True,differential=True,inside=1.)),
        ('broad','Broad pivot',dict(center=46,stroke=92,lift=8,duty=.60,
                                     pivot=True,differential=True,inside=1.)),
        # Like 41, with both sides driving forward. Lengthen the footprint
        # to keep support during the front-to-rear load transfer.
        ('sweep-walk','Sweep walk',dict(center=48,stroke=84,lift=8,duty=.60)),
        ('short-sweep','Short sweep',dict(center=50,stroke=68,lift=8,duty=.60)),
        ('wide-plus','Wide plus',dict(center=54,shift=6,stroke=72,lift=10)),
        ('low-sweep','Low sweep',dict(center=44,stroke=90,lift=6,duty=.60,
                                      pivot=True,differential=True,inside=1.)),
    ):
        gait = build(period=.6,depth=280,**params)
        gait.update(id='hardware-outward120-inverted-'+slug,name='Inverted '+name)
        if slug in ('reach','wide-plus'):
            gait['metadata']['min_trim_mm'] = -3
        if params.get('front_lift'):
            gait['metadata']['min_trim_mm'] = -4
        yield validate_gait(gait)


if __name__ == '__main__':
    for gait in (build(False), build(), fast(), turn(), traction(), tight_turn(), wide(), *high_step_gaits(), tucked(), *demo_gaits()):
        filename = gait['id'].removeprefix('hardware-outward120-')+'.json'
        dest = Path(__file__).resolve().parents[1]/'gaits/forward120'/filename
        dest.write_text(json.dumps(gait,separators=(',',':'))+'\n',encoding='utf8',newline='\n')

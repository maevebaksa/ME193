"""Opt-in short-stride crawl with separate lift, transfer and landing phases."""
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from me193.leg_coordinates import MODEL_ID, planar_ik, outward_sign
from me193.shared import validate_gait

DUTY=.80
OFFSETS={'fl':0.,'rr':.25,'fr':.5,'rl':.75}
STROKE=.050
LIFT=.035
DOWN=.215


def smooth(u):
    return u*u*u*(10+u*(-15+6*u))


def foot_target(leg,phase):
    cycle=(phase+OFFSETS[leg])%1
    if cycle<DUTY:
        sweep=STROKE*(.5-cycle/DUTY)
        lift=0.
    else:
        u=(cycle-DUTY)/(1-DUTY)
        if u<.25:
            sweep=-STROKE/2;lift=LIFT*smooth(u/.25)
        elif u<.75:
            sweep=STROKE*(-.5+smooth((u-.25)/.5));lift=LIFT
        else:
            sweep=STROKE/2;lift=LIFT*(1-smooth((u-.75)/.25))
    # Robot-forward sweep reverses sign in rear legs' local-outward coordinates.
    return .075+outward_sign(leg)*sweep, DOWN-lift


def build():
    frames=[]
    for i in range(256):
        phase=i/256;positions={'arm_l':0.,'arm_r':0.}
        for leg in OFFSETS:
            h,k=planar_ik(*foot_target(leg,phase))
            if abs(h)>math.radians(120) or not 0<=k<=math.radians(120):
                raise ValueError('Outside electrical range')
            # Preserve all phases while fitting the JSON UDP transport. This is
            # less than 0.0003 degrees of rounding error per joint.
            positions[leg+'_hip']=round(h,5);positions[leg+'_knee']=round(k,5)
        frames.append(dict(phase=phase,positions=positions))
    joints={}
    for name in frames[0]['positions']:
        values=[f['positions'][name] for f in frames];lo,hi=min(values),max(values)
        joints[name]=dict(offset_rad=(lo+hi)/2,amplitude_rad=(hi-lo)/2,phase_rad=0.)
    # Limit the actual piecewise-linear keyframe velocity, including wraparound.
    max_per_cycle=max(abs(frames[(i+1)%256]['positions'][n]-f['positions'][n])*256
                      for i,f in enumerate(frames) for n in joints)
    frequency=min(.5,2.5/max_per_cycle)
    return validate_gait(dict(schema_version=1,id='hardware-outward120-passive-foot-crawl',
        name='Passive-foot crawl - lift, step, lower',model_id=MODEL_ID,
        frequency_hz=frequency,joints=joints,
        trajectory=dict(period_s=1/frequency,frames=frames,front_only=False),
        metadata=dict(allow_turning=False,target_slew_rad_s=5.,hardware_validated=False,
            duty_factor=DUTY,leg_phase_cycles=OFFSETS,stroke_m=STROKE,lift_m=LIFT,
            max_target_joint_rate_rad_s=max_per_cycle*frequency,
            verification='Kinematic trial only. Three planned stance legs; no measured contact, passive-foot attitude or balance guarantee.')))


if __name__=='__main__':
    gait=build()
    (ROOT/'gaits/forward120/passive-foot-crawl.json').write_text(json.dumps(gait,indent=2)+'\n',encoding='utf-8',newline='\n')
    print(json.dumps({'frequency_hz':gait['frequency_hz'],'period_at_25_percent_s':4/gait['frequency_hz']}))

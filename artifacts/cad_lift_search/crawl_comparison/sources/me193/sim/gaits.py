"""Portable sinusoidal gaits and Cartesian foot-path demonstrations."""
import math
from .model import MODEL_ID, LEGS, JOINTS, ik
from me193.shared import sample_gait

def make_gait(parameters=None, pattern='trot'):
    p=dict(frequency_hz=1.5,hip_amplitude=.25,knee_amplitude=.2,hip_offset=-.5,knee_offset=.8,knee_phase=-1.)
    p.update(parameters or {})
    phases={'trot':[0,math.pi,math.pi,0],'pace':[0,math.pi,0,math.pi], 'bound':[0,0,math.pi,math.pi], 'walk':[0,math.pi,1.5*math.pi,.5*math.pi]}[pattern]
    joints={}
    for leg,phase in zip(LEGS,phases):
        joints[leg+'_hip']=dict(offset_rad=p['hip_offset'],amplitude_rad=p['hip_amplitude'],phase_rad=phase)
        joints[leg+'_knee']=dict(offset_rad=p['knee_offset'],amplitude_rad=p['knee_amplitude'],phase_rad=phase+p['knee_phase'])
    for name in ('arm_l','arm_r'):joints[name]=dict(offset_rad=0,amplitude_rad=0,phase_rad=0)
    return dict(schema_version=1,id='sim-'+pattern,name='Provisional '+pattern,model_id=MODEL_ID,frequency_hz=p['frequency_hz'],joints=joints)

def sample(gait,t):
    return sample_gait(gait,t)

def ik_targets(t,frequency=1,step=.05,height=.025):
    """Plan a closed foot path, then solve 2-link IK. Radians in same +y convention."""
    out={'arm_l':0.,'arm_r':0.}
    for leg,phase in zip(LEGS,(0,math.pi,math.pi,0)):
        theta=2*math.pi*frequency*t+phase
        h,k=ik(step*math.cos(theta),-.205+height*max(0,math.sin(theta)))
        out[leg+'_hip']=h;out[leg+'_knee']=k
    return out

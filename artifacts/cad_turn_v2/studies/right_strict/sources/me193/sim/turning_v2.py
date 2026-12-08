"""Research-only signed Cartesian turning with independent stance and swing timing.

No model forces, joint bounds, friction or passive-foot behavior are changed here.
The ankle pin is the IK endpoint; actual sole clearance must be measured in physics.
"""
import math
import numpy as np
from me193.cad.kinematics import fk,ik
from me193.shared import validate_gait

LEGS=('fl','fr','rl','rr')
DEFAULTS=dict(frequency_hz=.6,stroke_m=.055,lift_m=.04,duty_factor=.82,
              inner_ratio=-1.,rear_stroke_scale=.9,inner_rear_scale=1.,
              front_x_m=.16,rear_x_m=-.18,stance_z_m=-.21,
              inside_height_offset_m=0.,rear_phase_cycles=.25,phase_origin_cycles=0.,
              weight_shift_x_m=.015,weight_shift_roll_rad=.025,
              weight_shift_lead_cycles=.04,arm_angle=0.)
PLANNING_BOUNDS=dict(frequency_hz=(.15,1.5),stroke_m=(.005,.16),lift_m=(.005,.08),
                    duty_factor=(.51,.92),inner_ratio=(-2.,.8),
                    rear_stroke_scale=(.3,1.7),inner_rear_scale=(.3,1.7),
                    front_x_m=(.10,.24),rear_x_m=(-.25,-.08),stance_z_m=(-.23,-.16),
                    inside_height_offset_m=(-.015,.015),rear_phase_cycles=(.0,1.),phase_origin_cycles=(0.,1.),
                    weight_shift_x_m=(0.,.06),weight_shift_roll_rad=(0.,.12),
                    weight_shift_lead_cycles=(-.15,.15),arm_angle=(-.65,.15))

def make_turn(profile,parameters,direction,frame_count=96,command_margin_rad=.04):
    """Bake a signed turn as a forward-sampled portable research trajectory.

    ``rear_phase_cycles`` .25/.75 gives the two crawl orders; .5 gives diagonal
    trot. Intermediate values retain opposite front and rear pairs. Negative
    inside strokes reverse fore-aft stance motion, never the swing/lift clock.
    ``inner_rear_scale`` multiplies the rear inside stroke independently of the
    front inside stroke. Direction changes which physical side is inside.
    """
    if direction not in ('left','right'):raise ValueError('Turn direction must be left or right')
    if not isinstance(parameters,dict):raise ValueError('Parameters must be an object')
    if set(parameters)-set(DEFAULTS):raise ValueError('Unknown turn parameter')
    p=dict(DEFAULTS,**parameters)
    for key,(low,high) in PLANNING_BOUNDS.items():
        value=p[key]
        if isinstance(value,bool)or not isinstance(value,(int,float))or not math.isfinite(value)or not low<=value<=high:raise ValueError('Invalid '+key)
    if isinstance(frame_count,bool)or not isinstance(frame_count,int)or not 24<=frame_count<=128:raise ValueError('Frame count must be24..128')
    if isinstance(command_margin_rad,bool)or not isinstance(command_margin_rad,(int,float))or not math.isfinite(command_margin_rad)or not .03<=command_margin_rad<=.1:raise ValueError('Invalid command margin')
    expected={leg+'_'+joint for leg in LEGS for joint in ('hip','knee')}|{'arm_l','arm_r'}
    if set(profile['joints'])!=expected:raise ValueError('Expected exactly ten actuated joints')
    rho=p['rear_phase_cycles']%1.;origin=p['phase_origin_cycles']%1.;phases={leg:(value+origin)%1. for leg,value in {'fl':0.,'fr':.5,'rl':rho,'rr':(rho+.5)%1.}.items()}
    inside={'fl','rl'}if direction=='left'else{'fr','rr'}
    centers={};references={}
    for leg in LEGS:
        point=np.asarray(fk(profile,leg),dtype=float)
        point[0]=p['front_x_m']if leg.startswith('f')else p['rear_x_m']
        point[2]=p['stance_z_m']+(p['inside_height_offset_m']if leg in inside else 0.)
        centers[leg]=point;references[leg]=ik(profile,leg,point)
    frames=[];duty=p['duty_factor']
    for index in range(frame_count):
        phase=index/frame_count
        weights={leg:math.exp(4*(math.cos(2*math.pi*(phase-((1+duty)/2-phases[leg])+p['weight_shift_lead_cycles']))-1))for leg in LEGS}
        total=sum(weights.values())
        body_x=p['weight_shift_x_m']*sum(w*(1 if leg.startswith('r')else-1)for leg,w in weights.items())/total
        body_roll=p['weight_shift_roll_rad']*sum(w*(1 if leg.endswith('l')else-1)for leg,w in weights.items())/total
        positions={'arm_l':p['arm_angle'],'arm_r':p['arm_angle']}
        for leg in LEGS:
            cycle=(phase+phases[leg])%1.;point=centers[leg].copy()
            stroke=p['stroke_m']*(p['rear_stroke_scale']if leg.startswith('r')else 1.)
            if leg in inside:stroke*=p['inner_ratio']*(p['inner_rear_scale']if leg.startswith('r')else 1.)
            if cycle<duty:
                u=cycle/duty;point[0]+=stroke*(.5-u)
            else:
                u=(cycle-duty)/(1-duty)
                smooth=u*u*(3-2*u)-((1-duty)/duty)*(2*u**3-3*u**2+u)
                point[0]+=stroke*(-.5+smooth);point[2]+=p['lift_m']*math.sin(math.pi*u)**2
            point[0]-=body_x;point[2]-=body_roll*point[1]
            h,k=ik(profile,leg,point,reference=references[leg]);positions[leg+'_hip']=float(h);positions[leg+'_knee']=float(k)
        for name,value in positions.items():
            spec=profile['joints'][name]
            if not spec['min_rad']+command_margin_rad<=value<=spec['max_rad']-command_margin_rad:raise ValueError(name+' violates turn command margin')
        frames.append(dict(phase=phase,positions=positions))
    if profile.get('passive_foot_initialization')=='sole_down':
        initial=frames[0]['positions']
        for leg in LEGS:
            pin=profile.get('passive_joints',{}).get(leg+'_foot_pin')
            angle=-initial[leg+'_hip']-initial[leg+'_knee']
            if pin and pin.get('limited')and not pin['min_rad']<=angle<=pin['max_rad']:raise ValueError(leg+' initial sole-down pose exceeds passive CAD range')
    joints={}
    for name in profile['joints']:
        values=[f['positions'][name]for f in frames];joints[name]=dict(offset_rad=(min(values)+max(values))/2,amplitude_rad=(max(values)-min(values))/2,phase_rad=0.)
    gait=dict(schema_version=1,id='research-turn-v2-'+direction,name='Research '+direction+' turning study',model_id=profile['model_id'],frequency_hz=p['frequency_hz'],joints=joints,
              trajectory=dict(period_s=1/p['frequency_hz'],frames=frames,front_only=False),
              metadata=dict(research_only=True,requested_turn=direction,parameters=p,leg_phase_cycles=phases,arm_pose={'arm_l':p['arm_angle'],'arm_r':p['arm_angle']},
                            target_slew_rad_s=5.,allow_turning=False,ik_endpoint='ankle_pin_center',
                            command_semantics='Baked turn: simulate with forward sampler; not deployed to a robot/controller',
                            generator='signed Cartesian turn v2; linear stance and velocity-continuous recovery; lift clock never reversed'))
    return validate_gait(gait)

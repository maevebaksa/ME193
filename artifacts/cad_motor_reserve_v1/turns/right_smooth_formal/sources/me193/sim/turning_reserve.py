"""Signed-turn extension of the validated four-leg smoothstep trajectory.

The inside-side fore/aft sweep changes sign without changing its lift clock.
An inside ratio of one exactly preserves the underlying forward trajectory.
"""
import math
from me193.sim.turning_v2 import DEFAULTS as BASE_DEFAULTS,PLANNING_BOUNDS
from me193.sim.quadruped import make_quadruped_gait
from me193.cad.kinematics import fk,ik
from me193.shared import validate_gait

DEFAULTS=dict(BASE_DEFAULTS,stance_profile='smoothstep',left_stroke_scale=1.)
BOUNDS=dict(PLANNING_BOUNDS,inner_ratio=(-2.,1.),left_stroke_scale=(.4,1.6))

def make_turn(profile,parameters,direction,frame_count=96,command_margin_rad=.04):
    if direction not in ('left','right'):raise ValueError('Invalid turn direction')
    if not isinstance(parameters,dict)or set(parameters)-set(DEFAULTS):raise ValueError('Unknown turn parameter')
    p=dict(DEFAULTS,**parameters)
    if p['stance_profile']not in ('smoothstep','linear'):raise ValueError('Invalid stance profile')
    for name,(low,high)in BOUNDS.items():
        v=p[name]
        if isinstance(v,bool)or not isinstance(v,(int,float))or not math.isfinite(v)or not low<=v<=high:raise ValueError('Invalid '+name)
    phases={leg:(value+p['phase_origin_cycles'])%1 for leg,value in {'fl':0.,'fr':.5,'rl':p['rear_phase_cycles'],'rr':p['rear_phase_cycles']+.5}.items()}
    inside={'fl','rl'}if direction=='left'else{'fr','rr'}
    gait=make_quadruped_gait(profile,frequency_hz=p['frequency_hz'],stroke_m=p['stroke_m'],lift_m=p['lift_m'],duty_factor=p['duty_factor'],
        pattern='trot',front_x_m=p['front_x_m'],rear_x_m=p['rear_x_m'],stance_z_m=p['stance_z_m'],rear_stroke_scale=p['rear_stroke_scale'],
        left_stroke_scale=p['left_stroke_scale'],left_height_offset_m=p['inside_height_offset_m']if direction=='left'else 0.,
        right_height_offset_m=p['inside_height_offset_m']if direction=='right'else 0.,frame_count=frame_count,
        arm_pose={'arm_l':p['arm_angle'],'arm_r':p['arm_angle']},command_margin_rad=command_margin_rad,
        stance_profile=p['stance_profile'],phase_offsets=phases,weight_shift_x_m=p['weight_shift_x_m'],
        weight_shift_roll_rad=p['weight_shift_roll_rad'],weight_shift_lead_cycles=p['weight_shift_lead_cycles'])
    for frame in gait['trajectory']['frames']:
        phase=frame['phase'];positions=frame['positions']
        weights={leg:math.exp(4*(math.cos(2*math.pi*(phase-((1+p['duty_factor'])/2-phases[leg])+p['weight_shift_lead_cycles']))-1))for leg in phases}
        body_x=p['weight_shift_x_m']*sum(w*(1 if leg.startswith('r')else-1)for leg,w in weights.items())/sum(weights.values())
        for leg in inside:
            ratio=p['inner_ratio']*(p['inner_rear_scale']if leg.startswith('r')else 1.)
            if ratio==1.:continue
            angles=(positions[leg+'_hip'],positions[leg+'_knee']);point=fk(profile,leg,*angles)
            center=(p['front_x_m']if leg.startswith('f')else p['rear_x_m'])-body_x
            point[0]=center+ratio*(point[0]-center)
            h,k=ik(profile,leg,point,reference=angles);positions[leg+'_hip']=float(h);positions[leg+'_knee']=float(k)
        for name,value in positions.items():
            spec=profile['joints'][name]
            if not spec['min_rad']+command_margin_rad<=value<=spec['max_rad']-command_margin_rad:raise ValueError(name+' violates turn margin')
    if profile.get('passive_foot_initialization')=='sole_down':
        q=gait['trajectory']['frames'][0]['positions']
        for leg in phases:
            spec=profile['passive_joints'][leg+'_foot_pin'];angle=-q[leg+'_hip']-q[leg+'_knee']
            if spec.get('limited')and not spec['min_rad']<=angle<=spec['max_rad']:raise ValueError('Initial foot pin outside CAD limits')
    for name in gait['joints']:
        values=[frame['positions'][name]for frame in gait['trajectory']['frames']]
        gait['joints'][name].update(offset_rad=(min(values)+max(values))/2,amplitude_rad=(max(values)-min(values))/2)
    gait.update(id='research-reserve-turn-'+direction,name='Research reserve-constrained '+direction+' turn')
    gait['metadata'].update(parameters=p,requested_turn=direction,research_only=True,allow_turning=False,target_slew_rad_s=5.,
        generator='Quadruped trajectory with signed inside sweep; lift clock and weight transfer preserved',arm_pose={'arm_l':p['arm_angle'],'arm_r':p['arm_angle']})
    return validate_gait(gait)

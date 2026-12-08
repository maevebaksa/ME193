"""Four-leg Cartesian crawl/trot trajectories using the actual CAD IK."""
import math
from me193.cad.kinematics import fk,ik
from me193.shared import validate_gait

LEGS=('fl','fr','rl','rr')
PHASES={'crawl':{'fl':0.,'rr':.25,'fr':.5,'rl':.75},
        'trot':{'fl':0.,'rr':0.,'fr':.5,'rl':.5}}

def make_quadruped_gait(profile,frequency_hz=.3,stroke_m=.035,lift_m=.018,duty_factor=None,
                       pattern='crawl',front_x_m=.19,rear_x_m=-.10,stance_z_m=-.15,
                       rear_stroke_scale=1.,rear_lift_scale=1.,left_stroke_scale=1.,right_stroke_scale=1.,
                       left_height_offset_m=0.,right_height_offset_m=0.,frame_count=96,
                       toe_centers=None,arm_pose=None,command_margin_rad=.03,
                       stance_profile='smoothstep',phase_offsets=None,
                       weight_shift_x_m=0.,weight_shift_roll_rad=0.,weight_shift_lead_cycles=.04):
    """Return schema1 trajectory, all8 leg joints active, arms fixed.

    ``toe_centers`` optionally overrides neutral pin-center coordinates in
    base-frame meters; ``arm_pose`` maps arm_l/arm_r to fixed radians. Stance is a
    level backwards pin sweep; recovery lifts the pin and moves forward. Crawl duty>=.75
    with the default quarter-cycle offsets gives at most one planned recovery;
    custom offsets and actual contact must be checked separately. Linear stance
    uses a cubic recovery whose endpoint velocity matches the stance velocity.
    """
    if pattern not in PHASES:raise ValueError('pattern must be crawl or trot')
    if stance_profile not in ('smoothstep','linear'):raise ValueError('stance_profile must be smoothstep or linear')
    for value,limit,name in ((weight_shift_x_m,.06,'weight shift'),(weight_shift_roll_rad,.15,'weight roll'),(weight_shift_lead_cycles,.25,'weight lead')):
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or abs(value)>limit:raise ValueError(name+' is outside its finite planning bound')
    phases=dict(PHASES[pattern])
    if phase_offsets is not None:
        if not isinstance(phase_offsets,dict) or set(phase_offsets)!=set(LEGS):raise ValueError('phase_offsets must define all four legs')
        if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or not 0<=v<1 for v in phase_offsets.values()):raise ValueError('Phase offsets must be finite cycle fractions in[0,1)')
        phases=dict(phase_offsets)
    duty_factor=(.8 if pattern=='crawl' else .6) if duty_factor is None else duty_factor
    parameters=((frequency_hz,.05,1.5,'frequency'),(stroke_m,.002,.12,'stroke'),(lift_m,.001,.08,'lift'),
        (duty_factor,.75 if pattern=='crawl' else .35,.92,'duty'),(front_x_m,.08,.32,'front x'),
        (rear_x_m,-.32,.02,'rear x'),(stance_z_m,-.23,-.08,'stance z'),
        (rear_stroke_scale,.05,1.8,'rear stroke scale'),(rear_lift_scale,.05,1.8,'rear lift scale'),
        (left_stroke_scale,.4,1.6,'left stroke scale'),(right_stroke_scale,.4,1.6,'right stroke scale'),
        (left_height_offset_m,-.025,.025,'left height'),(right_height_offset_m,-.025,.025,'right height'),
        (command_margin_rad,0,.2,'command margin'))
    for v,lo,hi,label in parameters:
        if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or not lo<=v<=hi:raise ValueError('Invalid '+label)
    if isinstance(frame_count,bool) or not isinstance(frame_count,int) or not 24<=frame_count<=128:raise ValueError('frame_count must be24–128')
    required={leg+'_'+part for leg in LEGS for part in ('hip','knee')}|{'arm_l','arm_r'}
    if set(profile['joints'])!=required:raise ValueError('Profile must contain all10 joints')
    if set(toe_centers or {})-set(LEGS):raise ValueError('Unknown toe center')
    if set(arm_pose or {})-{'arm_l','arm_r'}:raise ValueError('Unknown arm joint')
    centers={};references={}
    for leg in LEGS:
        point=fk(profile,leg);point[0]=front_x_m if leg.startswith('f') else rear_x_m;point[2]=stance_z_m
        if toe_centers and leg in toe_centers:
            import numpy as np
            point=np.asarray(toe_centers[leg],dtype=float).copy()
            if point.shape!=(3,) or not np.isfinite(point).all():raise ValueError('Toe center must have3 finite coordinates')
        point[2]+=left_height_offset_m if leg.endswith('l') else right_height_offset_m
        references[leg]=ik(profile,leg,point)
        centers[leg]=point
    fixed={n:float(profile['joints'][n]['neutral_rad']) for n in ('arm_l','arm_r')};fixed.update(arm_pose or {})
    frames=[]
    for index in range(frame_count):
        phase=index/frame_count;positions=dict(fixed)
        weights={leg:math.exp(4*(math.cos(2*math.pi*(phase-((1+duty_factor)/2-phases[leg])+weight_shift_lead_cycles))-1)) for leg in LEGS}
        total_weight=sum(weights.values())
        body_x=weight_shift_x_m*sum(w*(1 if leg.startswith('r') else -1) for leg,w in weights.items())/total_weight
        body_roll=weight_shift_roll_rad*sum(w*(1 if leg.endswith('l') else -1) for leg,w in weights.items())/total_weight
        for leg in LEGS:
            cycle=(phase+phases[leg])%1.;point=centers[leg].copy()
            stroke=stroke_m*(rear_stroke_scale if leg.startswith('r') else 1.)*(left_stroke_scale if leg.endswith('l') else right_stroke_scale)
            lift=lift_m*(rear_lift_scale if leg.startswith('r') else 1.)
            if cycle<duty_factor:
                u=cycle/duty_factor;smooth=u if stance_profile=='linear' else u*u*(3-2*u);point[0]+=stroke*(.5-smooth)
            else:
                u=(cycle-duty_factor)/(1-duty_factor);smooth=u*u*(3-2*u)
                if stance_profile=='linear':smooth-=((1-duty_factor)/duty_factor)*(2*u**3-3*u**2+u)
                point[0]+=stroke*(-.5+smooth);point[2]+=lift*math.sin(math.pi*u)**2
            point[0]-=body_x;point[2]-=body_roll*point[1]
            h,k=ik(profile,leg,point,reference=references[leg]);positions[leg+'_hip']=float(h);positions[leg+'_knee']=float(k)
        for name,value in positions.items():
            spec=profile['joints'][name]
            if not isinstance(value,(float,int)) or not math.isfinite(value) or not spec['min_rad']+command_margin_rad<=value<=spec['max_rad']-command_margin_rad:
                raise ValueError(name+' trajectory violates joint limit margin')
        frames.append(dict(phase=phase,positions=positions))
    joints={}
    for name in profile['joints']:
        values=[f['positions'][name] for f in frames];low,high=min(values),max(values)
        joints[name]=dict(offset_rad=(low+high)/2,amplitude_rad=(high-low)/2,phase_rad=0.)
    gait=dict(schema_version=1,id='cad-four-leg-'+pattern,name='CAD four-leg '+pattern,model_id=profile['model_id'],frequency_hz=frequency_hz,joints=joints,
        trajectory=dict(period_s=1/frequency_hz,frames=frames,front_only=False),
        metadata=dict(generator='quadruped',pattern=pattern,hardware_validated=False,all_four_legs_active=True,paddle_slew_rad_s=1.,arm_pose=dict(fixed),
            stroke_m=stroke_m,lift_m=lift_m,duty_factor=duty_factor,front_x_m=front_x_m,rear_x_m=rear_x_m,stance_z_m=stance_z_m,
            rear_stroke_scale=rear_stroke_scale,rear_lift_scale=rear_lift_scale,left_stroke_scale=left_stroke_scale,right_stroke_scale=right_stroke_scale,
            left_height_offset_m=left_height_offset_m,right_height_offset_m=right_height_offset_m,
            weight_shift_x_m=weight_shift_x_m,weight_shift_roll_rad=weight_shift_roll_rad,weight_shift_lead_cycles=weight_shift_lead_cycles,
            toe_centers_m={k:v.tolist() for k,v in centers.items()},leg_phase_cycles=phases,stance_profile=stance_profile,command_margin_rad=command_margin_rad,
            pad_coverage='Contact edges covered, confirmed by user; friction coefficients unmeasured.'))
    return validate_gait(gait)

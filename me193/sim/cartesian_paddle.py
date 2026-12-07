"""Front-only Cartesian stance/recovery paths compiled into portable joint frames."""
import math
import numpy as np
from me193.cad.kinematics import fk,ik

def make_cartesian_paddle(profile,frequency_hz=.3,stroke_m=.04,lift_m=.02,duty_factor=.65,
                          front_hip_rad=.05,front_knee_rad=0.,rear_pose=None,mode='alternating',frame_count=80,
                          left_stroke_scale=1.,right_stroke_scale=1.,left_height_offset_m=0.,right_height_offset_m=0.):
    for value,low,high,name in ((frequency_hz,.05,2.,'frequency'),(stroke_m,.001,.1,'stroke'),(lift_m,0.,.08,'lift'),(duty_factor,.2,.85,'duty')):
        if isinstance(value,bool) or not isinstance(value,(float,int)) or not math.isfinite(value) or not low<=value<=high:raise ValueError('Invalid '+name)
    if mode not in ('alternating','synchronized'):raise ValueError('Invalid mode')
    for value,low,high,name in ((left_stroke_scale,.4,1.6,'left stroke scale'),(right_stroke_scale,.4,1.6,'right stroke scale'),
                                (left_height_offset_m,-.025,.025,'left foot height'),(right_height_offset_m,-.025,.025,'right foot height')):
        if isinstance(value,bool) or not isinstance(value,(float,int)) or not math.isfinite(value) or not low<=value<=high:raise ValueError('Invalid '+name)
    if isinstance(frame_count,bool) or not isinstance(frame_count,int) or not 16<=frame_count<=256:raise ValueError('frame_count must be16–256')
    fixed={n:float(s['neutral_rad']) for n,s in profile['joints'].items()}
    if set(rear_pose or {})-{'rl_hip','rl_knee','rr_hip','rr_knee'}:raise ValueError('Rear support pose contains non-rear joint')
    fixed.update(rear_pose or {})
    for name,value in fixed.items():
        s=profile['joints'][name]
        if not math.isfinite(value) or not s['min_rad']<=value<=s['max_rad']:raise ValueError('Invalid support pose')
    neutral={leg:fk(profile,leg,front_hip_rad,front_knee_rad) for leg in ('fl','fr')}
    neutral['fl'][2]+=left_height_offset_m;neutral['fr'][2]+=right_height_offset_m
    frames=[]
    for index in range(frame_count):
        phase=index/frame_count;positions=dict(fixed)
        for leg,offset in (('fl',0.),('fr',.5 if mode=='alternating' else 0.)):
            cycle=(phase+offset)%1.;point=neutral[leg].copy();stroke=stroke_m*(left_stroke_scale if leg=='fl' else right_stroke_scale)
            if cycle<duty_factor:
                u=cycle/duty_factor
                # Smooth at liftoff/touchdown; the entire stance remains level.
                smooth=u*u*(3-2*u);point[0]+=stroke*(.5-smooth)
            else:
                u=(cycle-duty_factor)/(1-duty_factor);smooth=u*u*(3-2*u)
                point[0]+=stroke*(-.5+smooth);point[2]+=lift_m*math.sin(math.pi*u)**2
            q=ik(profile,leg,point,reference=(front_hip_rad,front_knee_rad))
            positions[leg+'_hip'],positions[leg+'_knee']=map(float,q)
        frames.append(dict(phase=phase,positions=positions))
    joints={}
    for name in fixed:
        values=[f['positions'][name] for f in frames];lo,hi=min(values),max(values)
        joints[name]=dict(offset_rad=(hi+lo)/2,amplitude_rad=(hi-lo)/2,phase_rad=0.)
    return dict(schema_version=1,id='cad-ik-paddle',name='CAD Cartesian front paddle',model_id=profile['model_id'],frequency_hz=frequency_hz,joints=joints,
        trajectory=dict(period_s=1/frequency_hz,frames=frames,front_only=True),
        metadata=dict(hardware_validated=False,generator='cartesian_paddle',mode=mode,stroke_m=stroke_m,lift_m=lift_m,duty_factor=duty_factor,
                      front_hip_rad=front_hip_rad,front_knee_rad=front_knee_rad,left_stroke_scale=left_stroke_scale,right_stroke_scale=right_stroke_scale,
                      left_height_offset_m=left_height_offset_m,right_height_offset_m=right_height_offset_m,
                      pad_coverage='Contact edges covered, confirmed by user; friction coefficients remain unmeasured.',
                      description='Constant-height backwards stance, lifted forward recovery; rear and arms fixed.'))

def main():
    import json,itertools
    from pathlib import Path
    from me193.sim.runner import run_trial
    profile=json.loads(Path('models/cad/profile.json').read_text());out=Path('artifacts/cad_cartesian');out.mkdir(parents=True,exist_ok=True)
    results=[]
    candidates=list(itertools.product((.2,.4,.6),(.02,.04,.06),(.01,.02,.03),(.1,.25)))
    for index,(frequency,stroke,lift,rear_mu) in enumerate(candidates):
        parameters=dict(frequency_hz=frequency,stroke_m=stroke,lift_m=lift,mode='alternating')
        friction={name:[.8 if leg.startswith('f') else rear_mu,.005,.0001] for leg,name in profile['foot_geoms'].items()}
        target=out/f'trial_{index:03d}.json'
        if target.exists():record=json.loads(target.read_text())
        else:
            try:
                gait=make_cartesian_paddle(profile,**parameters)
                metrics=run_trial(gait,'models/cad/robot.xml',duration=18.,settle=3.,pad_friction=friction)
                record=dict(parameters=parameters,rear_mu=rear_mu,gait=gait,metrics=metrics)
            except ValueError as e:record=dict(parameters=parameters,rear_mu=rear_mu,error=str(e))
            target.write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8')
        results.append(record)
        metric=record.get('metrics',{});print(index,parameters,rear_mu,metric.get('phase_aligned_base_speed_m_s'),record.get('error'),flush=True)
    valid=[r for r in results if 'metrics'in r and not r['metrics']['fallen']]
    best=max(valid,key=lambda r:r['metrics']['phase_aligned_base_speed_m_s'])
    (out/'screening.json').write_text(json.dumps(dict(trials=results,selection_metric='phase_aligned_base_speed_m_s',winner=best),indent=2)+'\n',encoding='utf-8')
    friction={name:[.8 if leg.startswith('f') else best['rear_mu'],.005,.0001] for leg,name in profile['foot_geoms'].items()}
    verification=run_trial(best['gait'],'models/cad/robot.xml',duration=30.,settle=3.,pad_friction=friction,record_dir=out/'verification',video=True)
    positive=not verification['fallen'] and verification['phase_aligned_base_speed_m_s']>0 and verification['speed_m_s']>0
    (out/'summary.json').write_text(json.dumps(dict(training=best,verification=verification,positive_sustained=positive),indent=2)+'\n',encoding='utf-8')
    if positive:Path('gaits/cad/ik-paddle.json').write_text(json.dumps(best['gait'],indent=2)+'\n',encoding='utf-8')
    print('Verification',verification['phase_aligned_base_speed_m_s'],'published',positive,flush=True)

if __name__=='__main__':main()

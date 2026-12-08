"""Independent turning optimization with explicitly supplied motor-reserve gates.

The search engine is separated from physics/assessment so the observer contract
can be frozen and archived before any expensive evaluation is launched.
"""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse,copy,hashlib,json,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.turning_v2 import DEFAULTS,make_turn
from me193.sim.runner import run_trial
from me193.sim.motor_reserve import ReserveObserver,LIMITS
from scripts.optimize_turning_v2 import assess as assess_locomotion

BOUNDS=dict(frequency_hz=(.18,.7),stroke_m=(.012,.06),lift_m=(.015,.045),
    duty_factor=(.70,.9),inner_ratio=(-1.5,-.5),rear_stroke_scale=(.7,1.2),
    inner_rear_scale=(.7,1.3),front_x_m=(.10,.17),rear_x_m=(-.18,-.10),
    stance_z_m=(-.225,-.19),inside_height_offset_m=(-.004,.004),
    rear_phase_cycles=(.20,.80),weight_shift_x_m=(0,.025),
    weight_shift_roll_rad=(0,.05),weight_shift_lead_cycles=(-.02,.08),arm_angle=(-.6,-.3))

def write(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def optimize(evaluate,warm,method,seed,budget,out):
    """Run one independent, auditable method from the same warm observation.

    ``evaluate(parameters, path, proposal_metadata)`` returns a saved record.
    Every record has ``invalid_ik``; physics records also have ``score``,
    ``valid``, ``signed_yaw_rate_deg_s`` and the measured gate evidence. IK
    rejections are traced but do not consume the declared physics budget.
    """
    if method not in ('random','cem','hill'):raise ValueError('Unknown method')
    if budget<=0 or(method=='cem'and budget%4):raise ValueError('CEM budget must be divisible by four')
    names=list(BOUNDS);low=np.array([BOUNDS[n][0]for n in names]);high=np.array([BOUNDS[n][1]for n in names]);span=high-low
    rng=np.random.default_rng(seed);best=copy.deepcopy(warm);out=Path(out)
    center=np.clip(np.array([warm['parameters'][n]for n in names]),low,high)
    sigma=.16*span;hill_scale=.06;population=[];history=[];attempts=0
    best_yaw=warm['signed_yaw_rate_deg_s']if warm['valid']else None
    for iteration in range(budget):
        for retry in range(2000):
            if method=='random':raw=rng.uniform(low,high)
            elif method=='cem':raw=rng.normal(center,sigma)
            else:raw=rng.normal([best['parameters'][n]for n in names],hill_scale*span)
            values=np.clip(raw,low,high);parameters=copy.deepcopy(warm['parameters'])
            parameters.update({n:float(v)for n,v in zip(names,values)})
            metadata=dict(method=method,seed=seed,iteration=iteration+1,proposal_index=attempts,raw_proposal=raw.tolist())
            path=out/f'proposal_{attempts:04d}.json';attempts+=1
            record=evaluate(parameters,path,metadata)
            if record['invalid_ik']:continue
            improved=record['score']>best['score']
            if improved:best=record
            if record['valid']:best_yaw=max(best_yaw if best_yaw is not None else -float('inf'),record['signed_yaw_rate_deg_s'])
            if method=='cem':
                population.append((values,record['score']))
                if len(population)==4:
                    pool=population+[(np.array([best['parameters'][n]for n in names]),best['score'])]
                    elite=np.array([r[0]for r in sorted(pool,key=lambda r:r[1],reverse=True)[:2]])
                    center=elite.mean(axis=0);sigma=np.maximum(elite.std(axis=0),.025*span);population=[]
            elif method=='hill':hill_scale=float(np.clip(hill_scale*(1.1 if improved else .85),.015,.15))
            history.append(dict(physics_evaluation=iteration+1,proposal_index=attempts-1,score=record['score'],valid=record['valid'],
                yaw_rate=record['signed_yaw_rate_deg_s'],best_score=best['score'],best_valid_yaw_rate=best_yaw,accepted=improved))
            state=dict(best=best,history=history,attempts=attempts,invalid_ik=attempts-len(history),rng_state=rng.bit_generator.state,
                center=center.tolist(),sigma=sigma.tolist(),hill_scale=hill_scale,
                population=[dict(vector=v.tolist(),score=s)for v,s in population])
            write(out/'checkpoint.json',state)
            print(method,seed,iteration+1,'valid',record['valid'],'yaw',record['signed_yaw_rate_deg_s'],'score',record['score'],flush=True)
            break
        else:raise RuntimeError('No IK-feasible proposal after 2000 attempts; preserve diagnostics')
    write(out/'complete.json',dict(**state,completed=True,physics_evaluations=budget))
    return state

def assess(metrics,direction,max_excursion):
    result=assess_locomotion(metrics,direction,max_excursion)
    reserve=metrics['stability']['motor_reserve']
    for key in ('peak_utilization','rms_tracking_deg','peak_tracking_deg'):
        if not math.isfinite(reserve[key]):raise ValueError('Nonfinite reserve observation')
    result['gates'].update(reserve['gates']);result['valid']=all(result['gates'].values())
    result['reserve']=reserve
    for name,key,limit in (('reserve','peak_utilization',LIMITS['max_utilization']),
        ('tracking_rms','rms_tracking_deg',LIMITS['rms_tracking_deg']),('tracking_peak','peak_tracking_deg',LIMITS['peak_tracking_deg'])):
        result['violation_terms'][name]=4*math.log1p(max(0.,reserve[key]/limit-1))
    if not result['valid']:result['score']=-1-sum(result['violation_terms'].values())
    return result

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-dir',required=True);parser.add_argument('--direction',choices=['left','right'],required=True)
    parser.add_argument('--out',required=True);parser.add_argument('--seeds',nargs='+',type=int,default=[19431,19432])
    parser.add_argument('--budget',type=int,default=8);parser.add_argument('--duration',type=float,default=25.)
    parser.add_argument('--settle',type=float,default=5.);parser.add_argument('--max-excursion',type=float,default=.06)
    parser.add_argument('--screen-only',action='store_true');parser.add_argument('--dry-check',action='store_true')
    args=parser.parse_args();out=Path(args.out);model_dir=Path(args.model_dir)
    profile=json.loads((model_dir/'profile.json').read_text(encoding='utf-8'));model=model_dir/'robot.xml'
    if args.duration<=args.settle or args.max_excursion<=0 or args.budget<=0 or args.budget%4:raise ValueError('Invalid budget or protocol')
    screens=[]
    for x,r,z in ((.12,-.12,-.215),(.14,-.12,-.215),(.12,-.16,-.215),(.14,-.16,-.23)):
        for frequency in (.2,.35):
            screens.append(dict(DEFAULTS,front_x_m=x,rear_x_m=r,stance_z_m=z,frequency_hz=frequency,
                stroke_m=.02,lift_m=.025,duty_factor=.8,weight_shift_x_m=.01,weight_shift_roll_rad=.02,arm_angle=-.6))
    if args.dry_check:
        for i,p in enumerate(screens):
            try:g=make_turn(profile,p,args.direction);print(i,'IK valid',len(json.dumps(g)))
            except ValueError as error:print(i,'IK rejected',str(error))
        return
    sources=[Path('scripts/optimize_reserve_turns.py'),Path('scripts/optimize_turning_v2.py'),Path('me193/sim/turning_v2.py'),
        Path('me193/sim/motor_reserve.py'),Path('me193/sim/stability.py'),Path('me193/sim/runner.py'),Path('me193/sim/clearance.py'),
        Path('me193/cad/kinematics.py'),Path('me193/shared.py'),Path('me193/trajectory.py'),model,model_dir/'profile.json']
    manifest=dict(model_id=profile['model_id'],direction=args.direction,bounds=BOUNDS,seeds=args.seeds,methods=['random','cem','hill'],
        physics_budget_per_method_seed=args.budget,screen_parameters=screens,duration_s=args.duration,settle_s=args.settle,
        max_excursion_m=args.max_excursion,limits=LIMITS,target_slew_rad_s=5,control_interval_s=.02,initial_sole_clearance_m=.003,
        hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest()for p in sources},
        limitations='Estimated6V raw-PD motor reserve, not measured load/thermal FoS; post-settle qualification only; no gates relaxed.')
    manifest=json.loads(json.dumps(manifest))
    if(out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest,'Preserve changed study'
    write(out/'manifest.json',manifest)
    for path in sources:
        target=out/'sources'/path;target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(path.read_bytes())
    def evaluate(parameters,path,metadata):
        if path.exists():
            record=json.loads(path.read_text());assert record['parameters']==parameters;return record
        try:gait=make_turn(profile,parameters,args.direction)
        except ValueError as error:
            record=dict(parameters=parameters,invalid_ik=True,error=str(error),**metadata);write(path,record);return record
        metrics=run_trial(gait,model,duration=args.duration,settle=args.settle,control_interval_s=.02,paddle_slew_rad_s=5,
            initial_sole_clearance_m=.003,observer=ReserveObserver(settle_s=args.settle,control_interval_s=.02))
        record=dict(parameters=parameters,gait=gait,metrics=metrics,invalid_ik=False,**assess(metrics,args.direction,args.max_excursion),**metadata)
        write(path,record);return record
    warm=[]
    for i,parameters in enumerate(screens):
        record=evaluate(parameters,out/'screen'/f'candidate_{i:02d}.json',dict(screen_index=i));warm.append(record)
        if not record['invalid_ik']:print('screen',i,'valid',record['valid'],'utilization',record['reserve']['peak_utilization'],'score',record['score'],flush=True)
    measured=[r for r in warm if not r['invalid_ik']]
    if not measured:raise RuntimeError('No IK-feasible screen candidates')
    selected=max(measured,key=lambda r:r['score']);write(out/'selected_warm.json',selected)
    write(out/'screen_summary.json',dict(physics_evaluations=len(measured),valid_count=sum(r['valid']for r in measured),best=selected))
    if args.screen_only:return
    results={}
    for method in ('random','cem','hill'):
        for seed in args.seeds:
            results[f'{method}_{seed}']=optimize(evaluate,selected,method,seed,args.budget,out/f'{method}_{seed}')
            write(out/'progress.json',dict(completed_runs=list(results),best=max([selected]+[r['best']for r in results.values()],key=lambda r:r['score'])))
    best=max([selected]+[r['best']for r in results.values()],key=lambda r:r['score'])
    write(out/'complete.json',dict(physics_evaluations=sum(len(r['history'])for r in results.values()),screen_physics=len(measured),
        invalid_ik=sum(r['invalid_ik']for r in results.values()),best=best,qualified=best['valid'],runs=results))

if __name__=='__main__':main()

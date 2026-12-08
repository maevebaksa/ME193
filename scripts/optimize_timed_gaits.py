"""Seeded matched-budget search with a conditional timed servo-reference hypothesis."""
import os
for k in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[k]='1'
import argparse,hashlib,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from me193.sim.timed_runner import run_trial
from me193.sim.timed_reference import TimedReserveObserver
from me193.sim.turning_reserve import make_turn
from scripts.optimize_reserve_forward_v2 import make_gait,assess as forward_assess
from scripts.optimize_reserve_turns_v3 import shaped_assess

SOURCES={
'forward':'artifacts/cad_motor_reserve_v1/forward/speed_grid_v2/proposal_06.json',
'left':'artifacts/cad_motor_reserve_v1/turns/left_local_v1/random_19611/proposal_0001.json',
'right':'artifacts/cad_motor_reserve_v1/turns/right_rear_hill/hill_19471/proposal_0006.json'}
# Local bounds retain both support-posture and timing variation; explicit broad screens are separate.
COMMON=dict(frequency_hz=(.25,.85),stroke_m=(.008,.045),lift_m=(.014,.035),duty_factor=(.58,.78),front_x_m=(.17,.20),rear_x_m=(-.17,-.135),stance_z_m=(-.23,-.215))

def write(path,data):
 path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def assess(m,motion):
 a=forward_assess(m) if motion=='forward' else shaped_assess(m,motion,.06)
 speed=m['speed_cm_s'] if motion=='forward' else a['signed_yaw_rate_deg_s']
 a['speed']=speed
 if a['valid']:a['score']=100+speed
 return a

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--motion',choices=list(SOURCES),required=True);p.add_argument('--out',required=True)
 p.add_argument('--seeds',type=int,nargs='+',default=[20131,20132]);p.add_argument('--budget',type=int,default=6);p.add_argument('--dry-run',action='store_true');args=p.parse_args()
 out=Path(args.out);model=ROOT/'models/cad_mass_v5/robot.xml';profile=json.loads(model.with_name('profile.json').read_text());source=ROOT/SOURCES[args.motion];base=json.loads(source.read_text())['parameters']
 bounds=dict(COMMON)
 if args.motion=='forward':bounds.update(rear_stroke_scale=(.8,1.4),rear_phase_cycles=(0,.06))
 else:bounds.update(inner_ratio=(-.6,.3),rear_stroke_scale=(1.,1.7),rear_phase_cycles=(.47,.54))
 # Posture broadening and high-speed alternatives, deliberately outside local optimizer box.
 specs=[base,dict(base,frequency_hz=.7),dict(base,stroke_m=.06),dict(base,frequency_hz=.8,stroke_m=.10),dict(base,frequency_hz=.6,stroke_m=.04,front_x_m=.19,rear_x_m=-.18,stance_z_m=-.21,lift_m=.03),dict(base,frequency_hz=.4,duty_factor=.82,rear_phase_cycles=.25)]
 paths=[Path(__file__).resolve(),source,model,model.with_name('profile.json')]+list((model.parent/'meshes').glob('*.stl'))
 paths += [ROOT/x for x in ['me193/sim/timed_runner.py','me193/sim/timed_reference.py','me193/sim/motor_reserve.py','me193/sim/stability.py','me193/sim/clearance.py','me193/sim/quadruped.py','me193/sim/turning_reserve.py','me193/sim/turning_v2.py','me193/cad/kinematics.py','me193/shared.py','me193/trajectory.py','scripts/optimize_reserve_forward_v2.py','scripts/optimize_reserve_turns_v3.py','scripts/optimize_reserve_turns.py','scripts/optimize_turning_v2.py']]
 manifest=dict(motion=args.motion,reference_mode='previous_reference',alternative_hypothesis='measured_angle tested separately, not qualification gate',model_id=profile['model_id'],duration_s=25,settle_s=5,control_interval_s=.02,initial_sole_clearance_m=.003,target_slew_rad_s=5,methods=['random','hill'],seeds=args.seeds,budget_per_method_seed=args.budget,bounds=bounds,screen_parameters=specs,objective='Maximum strictly qualified signed speed; invalid proposals ranked by unchanged feasibility deficits',warm_selection='Best new timed screen, shared by all runs and excluded from optimizer budget',hashes={q.relative_to(ROOT).as_posix():hashlib.sha256(q.read_bytes()).hexdigest()for q in paths})
 manifest=json.loads(json.dumps(manifest))
 if args.dry_run:
  for s in specs:
   try:(make_gait(profile,s) if args.motion=='forward' else make_turn(profile,s,args.motion));print('IK valid')
   except ValueError as e:print('IK rejected',e)
  return
 if(out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest
 write(out/'manifest.json',manifest)
 for q in paths:
  target=out/'sources'/q.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(q.read_bytes())
 def evaluate(params,path):
  if path.exists():
   r=json.loads(path.read_text());assert r['parameters']==params;return r
  try:gait=make_gait(profile,params)if args.motion=='forward'else make_turn(profile,params,args.motion)
  except ValueError as e:
   r=dict(parameters=params,invalid_ik=True,error=str(e));write(path,r);return r
  m=run_trial(gait,model,duration=25,settle=5,control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,reference_mode='previous_reference',observer=TimedReserveObserver(settle_s=5,control_interval_s=.02))
  r=dict(parameters=params,gait=gait,metrics=m,invalid_ik=False,source=str(path),**assess(m,args.motion));write(path,r)
  print(args.motion,path.name,'valid',r['valid'],'speed',round(r['speed'],4),'util',round(m['stability']['motor_reserve']['peak_utilization'],4),flush=True)
  return r
 screens=[evaluate(s,out/'screens'/f'candidate_{i:02d}.json')for i,s in enumerate(specs)]
 warm=max([r for r in screens if not r['invalid_ik']],key=lambda r:r['score']);write(out/'warm.json',warm)
 names=list(bounds);low=np.array([bounds[n][0]for n in names]);high=np.array([bounds[n][1]for n in names]);span=high-low
 states={f'{method}_{seed}':dict(method=method,seed=seed,rng=np.random.default_rng(seed),best=warm,sigma=.035,attempts=0,history=[])for method in ('random','hill')for seed in args.seeds}
 for iteration in range(args.budget):
  for name,s in states.items():
   for retry in range(1000):
    attempt=s['attempts'];s['attempts']+=1
    raw=s['rng'].uniform(low,high)if s['method']=='random'else s['rng'].normal([s['best']['parameters'][n]for n in names],span*s['sigma'])
    params=dict(warm['parameters']);params.update(zip(names,map(float,np.clip(raw,low,high))))
    r=evaluate(params,out/name/f'proposal_{attempt:04d}.json')
    if not r['invalid_ik']:break
   else:raise RuntimeError('No feasible IK proposal after1000 attempts')
   improved=r['score']>s['best']['score']
   if improved:s['best']=r
   if s['method']=='hill':s['sigma']=float(np.clip(s['sigma']*(1.15 if improved else .85),.008,.12))
   s['history'].append(dict(evaluation=iteration+1,proposal=attempt,source=r['source'],valid=r['valid'],speed=r['speed'],score=r['score'],accepted=improved,best_score=s['best']['score'],best_qualified_speed=s['best']['speed']if s['best']['valid']else None,sigma=s['sigma']))
   checkpoint={k:v for k,v in s.items()if k!='rng'};checkpoint['rng_state']=s['rng'].bit_generator.state;write(out/name/'checkpoint.json',checkpoint)
   best=max([state['best']for state in states.values()],key=lambda r:r['score']);write(out/'progress.json',dict(completed_physics=sum(len(x['history'])for x in states.values()),best=best))
 results={name:{k:v for k,v in s.items()if k!='rng'}for name,s in states.items()}
 write(out/'complete.json',dict(physics_evaluations=sum(len(s['history'])for s in states.values()),invalid_ik=sum(s['attempts']-len(s['history'])for s in states.values()),screen_physics=sum(not r['invalid_ik']for r in screens),screen_invalid_ik=sum(r['invalid_ik']for r in screens),best=max([s['best']for s in states.values()],key=lambda r:r['score']),runs=results))
if __name__=='__main__':main()

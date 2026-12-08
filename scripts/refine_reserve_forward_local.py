"""Small deterministic local refinement near a faster reserve-boundary candidate."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward_v2 import make_gait,assess
from me193.sim.runner import run_trial
from me193.sim.motor_reserve import ReserveObserver

def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--budget',type=int,default=12);args=parser.parse_args()
 out=ROOT/'artifacts/cad_motor_reserve_v1/forward/fine_local_v1'
 if out.exists():raise ValueError('Preserve existing local study')
 out.mkdir(parents=True);source=ROOT/'artifacts/cad_motor_reserve_v1/fine_lift_05mm/summary.json';warm=json.loads(source.read_text())['cases'][0]
 best=dict(parameters=warm['parameters'],metrics=warm['metrics'],**assess(warm['metrics']),record_path=source.relative_to(ROOT).as_posix()+'#cases/0')
 profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
 coords=[('front_x_m',.0015,.16,.20),('frequency_hz',.01,.25,.4),('lift_m',.00025,.012,.023),('stance_z_m',.001,-.23,-.205),('rear_x_m',.0015,-.18,-.13),('duty_factor',.01,.6,.75)]
 files=[source,Path(__file__),ROOT/'scripts/optimize_reserve_forward_v2.py']+[ROOT/'me193/sim'/name for name in ('motor_reserve.py','runner.py','stability.py','clearance.py','quadruped.py')]+[ROOT/'me193/cad/kinematics.py',ROOT/'me193/shared.py',ROOT/'me193/trajectory.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json']
 hashes={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
 manifest=dict(method='one declared combined feasibility proposal then deterministic coordinate polling',budget=args.budget,coordinates=coords,
  combined_change_from_warm=dict(front_x_m=.002,lift_m=.00025,frequency_hz=-.01),formal_comparison_calls=0,source_hashes=hashes)
 def write(path,data):path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8')
 write(out/'manifest.json',manifest)
 for p in files:
  target=out/'sources'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(p.read_bytes())
 count=0;attempt=0;history=[]
 def evaluate(params,label):
  nonlocal count,attempt
  attempt+=1
  try:g=make_gait(profile,params)
  except ValueError as error:write(out/f'rejected_{attempt:03d}.json',dict(parameters=params,error=str(error),invalid_ik=True));return None
  m=run_trial(g,ROOT/'models/cad_mass_v5/robot.xml',duration=5+4/params['frequency_hz']+.02,settle=5,control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,observer=ReserveObserver())
  count+=1;path=out/f'proposal_{count:03d}.json';r=dict(parameters=params,gait=g,metrics=m,invalid_ik=False,label=label,record_path=path.relative_to(ROOT).as_posix(),**assess(m));write(path,r)
  print(count,label,'valid',r['valid'],'cm/s',round(m['speed_m_s']*100,4),'util',round(m['stability']['motor_reserve']['peak_utilization'],4),'lift',{k:v['cycle_fraction'] for k,v in m['foot_lift']['legs'].items()},flush=True);return r
 params=dict(best['parameters'])
 for key,delta in manifest['combined_change_from_warm'].items():params[key]+=delta
 first=evaluate(params,'combined_targeted')
 if first and first['score']>best['score']:best=first
 mesh=1.
 while count<args.budget:
  improved=False
  for key,step,lo,hi in coords:
   poll=[];incumbent=best
   for sign in (-1,1):
    if count>=args.budget:break
    params=dict(incumbent['parameters']);params[key]=max(lo,min(hi,params[key]+sign*step*mesh))
    r=evaluate(params,key+('_minus' if sign<0 else '_plus'))
    if r:poll.append(r)
   if poll:
    candidate=max(poll,key=lambda r:r['score'])
    if candidate['score']>best['score']:best=candidate;improved=True
   history.append(dict(physics_calls=count,coordinate=key,mesh=mesh,best_score=best['score'],best_valid=best['valid'],best_record=best['record_path']))
   write(out/'progress.json',dict(complete=False,physics_calls=count,attempts=attempt,best=best,history=history))
   if count>=args.budget:break
  if not improved:mesh*=.5
  if mesh<.125:break
 assert hashes=={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
 write(out/'complete.json',dict(complete=True,physics_calls=count,attempts=attempt,best=best,history=history))

if __name__=='__main__':main()

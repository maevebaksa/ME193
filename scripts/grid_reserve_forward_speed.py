"""Coupled frequency/stride grid with exact prior-observation caching; fixed geometry."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward_v2 import make_gait,assess
from me193.sim.runner import run_trial
from me193.sim.motor_reserve import ReserveObserver

def main():
 out=ROOT/'artifacts/cad_motor_reserve_v1/forward/speed_grid_v2'
 if out.exists():raise ValueError('Preserve previous grid')
 out.mkdir(parents=True);source=ROOT/'artifacts/cad_motor_reserve_v1/forward/speed_local_v1/proposal_08.json';best=json.loads(source.read_text());assert best['valid']
 seed=dict(best['parameters']);stride=seed['stroke_m'];cases=[(.475,stride),(.5,stride),(.4,.018),(.4,.020),(.35,.020),(.35,.022),(.375,.022),(.4,.022),(.425,.018),(.425,.020),(.475,.016),(.5,.016)]
 profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text());files=[source,Path(__file__),ROOT/'scripts/optimize_reserve_forward_v2.py']+[ROOT/'me193/sim'/n for n in ('motor_reserve.py','runner.py','stability.py','clearance.py','quadruped.py')]+[ROOT/'me193/cad/kinematics.py',ROOT/'me193/shared.py',ROOT/'me193/trajectory.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json']
 sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();hashes={p.relative_to(ROOT).as_posix():sha(p) for p in files}
 def write(p,d):p.write_text(json.dumps(d,indent=2,allow_nan=False)+'\n',encoding='utf-8')
 write(out/'manifest.json',dict(method='declared two-dimensional frequency/stride grid',proposals=cases,maximum_new_physics=12,fixed_parameters=seed,source_hashes=hashes,cache_policy='Exact parameter and full generated-gait equality; preserve original source hash and do not count reused physics again'))
 for p in files:
  dest=out/'sources'/p.relative_to(ROOT);dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(p.read_bytes())
 cache=[]
 for folder in ('formal_v2','speed_local_v1'):
  for p in (ROOT/'artifacts/cad_motor_reserve_v1/forward'/folder).rglob('proposal_*.json'):
   if 'sources' in p.parts or 'aborted_seed_reuse' in p.parts:continue
   r=json.loads(p.read_text())
   if not r.get('invalid_ik',False):cache.append((p,r))
 results=[];calls=0
 for index,(frequency,stroke) in enumerate(cases):
  params=dict(seed,frequency_hz=frequency,stroke_m=stroke)
  try:gait=make_gait(profile,params)
  except ValueError as error:results.append(dict(parameters=params,invalid_ik=True,error=str(error)));continue
  reused=next(((p,r) for p,r in cache if r['parameters']==params and r['gait']==gait),None)
  if reused:
   p,r=reused;m=r['metrics'];provenance=dict(source=p.relative_to(ROOT).as_posix(),sha256=sha(p))
  else:
   m=run_trial(gait,ROOT/'models/cad_mass_v5/robot.xml',duration=5+4/frequency+.02,settle=5,control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,observer=ReserveObserver());calls+=1;provenance=None
  path=out/f'proposal_{index+1:02d}.json';row=dict(parameters=params,gait=gait,metrics=m,invalid_ik=False,reused_observation=provenance,record_path=path.relative_to(ROOT).as_posix(),**assess(m));write(path,row);results.append(row)
  if row['valid'] and m['speed_m_s']>best['metrics']['speed_m_s']:best=row
  write(out/'progress.json',dict(complete=False,new_physics_calls=calls,completed_proposals=len(results),best=best,results=results))
  print(index+1,frequency,stroke,'valid',row['valid'],'cm/s',round(m['speed_m_s']*100,4),'util',round(m['stability']['motor_reserve']['peak_utilization'],4),'best',round(best['metrics']['speed_m_s']*100,4),flush=True)
 assert hashes=={p.relative_to(ROOT).as_posix():sha(p) for p in files}
 write(out/'complete.json',dict(complete=True,new_physics_calls=calls,completed_proposals=len(results),best=best,results=results))

if __name__=='__main__':main()

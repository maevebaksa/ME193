"""Bounded motor-driven weight-transfer optimization with measured lift gates."""
from pathlib import Path
import sys,json,hashlib,math
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_lift_screen import qualifies,score as lift_score
from scripts.run_quadruped_study import write

def score(m):return lift_score(m)-.035*abs(math.radians(m['final_heading_change_deg']))-.5*abs(m['lateral_displacement_m'])/m['measured_interval_s']-.0002*max(0,m['maximum_body_tilt_deg']-10)
def main():
 out=Path('artifacts/cad_lift_search/weight_transfer');out.mkdir(exist_ok=True);profile=json.loads(Path('models/cad_bracket/profile.json').read_text());seed=json.loads(Path('artifacts/cad_lift_search/linear_screen/trial_05.json').read_text())['parameters'];sources={}
 for source,name in [('me193/sim/runner.py','runner_at_study.py'),('me193/sim/clearance.py','clearance_at_study.py'),('me193/sim/quadruped.py','generator_at_study.py')]:
  b=Path(source).read_bytes();(out/name).write_bytes(b);sources[source]=hashlib.sha256(b).hexdigest()
 write(out/'manifest.json',dict(sources=sources,screen_count=8,local_count=16,seed=19341,duration_s=24,settle_s=4,initial_sole_clearance_m=.003,cap_rad_s=3,model_id=profile['model_id'],initial_parameters=seed))
 def evaluate(params,path):
  if path.exists():return json.loads(path.read_text())
  try:
   g=make_quadruped_gait(profile,**params);g['metadata'].update(target_slew_rad_s=3.,paddle_slew_rad_s=3.);m=run_trial(g,'models/cad_bracket/robot.xml',duration=24,settle=4,paddle_slew_rad_s=3,initial_sole_clearance_m=.003);r=dict(parameters=params,cap_rad_s=3.,gait=g,metrics=m,score=score(m),qualified=qualifies(m),invalid=False)
  except ValueError as e:r=dict(parameters=params,invalid=True,error=str(e))
  write(path,r);return r
 cases=[dict(seed,weight_shift_x_m=x,weight_shift_roll_rad=roll,weight_shift_lead_cycles=.04)for x in (0.,.012,.024)for roll in(0.,.04)]
 cases.extend([dict(seed,weight_shift_x_m=x,weight_shift_roll_rad=.04,weight_shift_lead_cycles=.04,arm_pose={'arm_l':-.6,'arm_r':-.6})for x in(.012,.024)])
 records=[]
 for i,params in enumerate(cases):
  r=evaluate(params,out/f'screen_{i:02d}.json');records.append(r);print('screen',i,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),{leg:round(v['cycle_fraction'],2)for leg,v in r.get('metrics',{}).get('foot_lift',{}).get('legs',{}).items()},r.get('error'),flush=True)
 best=max([r for r in records if not r['invalid']],key=lambda r:r['score']);params=dict(best['parameters']);bestscore=best['score'];rng=np.random.default_rng(19341)
 bounds=[('frequency_hz',.035,.12,.45),('stroke_m',.004,.012,.06),('lift_m',.004,.025,.065),('duty_factor',.012,.75,.85),('front_x_m',.004,.14,.20),('rear_x_m',.005,-.15,-.07),('stance_z_m',.003,-.205,-.17),('weight_shift_x_m',.005,0,.035),('weight_shift_roll_rad',.01,0,.08),('weight_shift_lead_cycles',.012,0,.09)]
 for i in range(16):
  proposal=dict(params)
  for name,sd,low,high in bounds:proposal[name]=float(np.clip(rng.normal(proposal[name],sd),low,high))
  r=evaluate(proposal,out/f'local_{i:02d}.json');records.append(r)
  if not r['invalid']and r['score']>bestscore:bestscore=r['score'];params=proposal
  print('local',i,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),{leg:round(v['cycle_fraction'],2)for leg,v in r.get('metrics',{}).get('foot_lift',{}).get('legs',{}).items()},r.get('error'),flush=True)
 candidates=sorted([r for r in records if not r['invalid']],key=lambda r:(r['qualified'],r['score']),reverse=True)[:3];verified=[]
 for i,r in enumerate(candidates):
  checks={}
  for t in (30,60):
   folder=out/f'candidate_{i}_{t}s'
   if (folder/'metrics.json').exists():m=json.loads((folder/'metrics.json').read_text())
   else:m=run_trial(r['gait'],'models/cad_bracket/robot.xml',duration=t,settle=5,paddle_slew_rad_s=3,initial_sole_clearance_m=.003,record_dir=folder)
   checks[str(t)]=m;print('verification',i,t,m['speed_cm_s'],qualifies(m),{leg:round(v['cycle_fraction'],2)for leg,v in m['foot_lift']['legs'].items()},flush=True)
  verified.append(dict(source=r,metrics=checks,qualified=all(qualifies(m)for m in checks.values()),evidence_directories={str(t):str(out/f'candidate_{i}_{t}s')for t in(30,60)}))
 write(out/'summary.json',dict(verified=verified))
if __name__=='__main__':main()

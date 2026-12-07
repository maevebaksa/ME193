"""Paired controller-slew assumptions and bounded timing refinement; motor physics unchanged."""
import sys,json,math,hashlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_quadruped_study import qualifies as base_qualifies,write
out=Path('artifacts/cad_bracket_slew_search');out.mkdir(exist_ok=True);profile=json.loads(Path('models/cad_bracket/profile.json').read_text());model='models/cad_bracket/robot.xml'
def qualifies(m):return base_qualifies(m) and m['feet_never_inverted']
def score(m):return m['phase_aligned_base_speed_m_s']-.035*abs(math.radians(m['final_heading_change_deg']))-.5*abs(m['lateral_displacement_m'])/m['measured_interval_s']-(1. if m['fallen'] or not m['feet_never_inverted'] else 0.)-10*max(0.,.02-m['minimum_joint_limit_margin_rad'])
checks=[]
for p,key in [('artifacts/cad_quadruped_bracket/search_summary.json','verified'),('artifacts/cad_quadruped_bracket/refinement/summary.json','candidates')]:checks.extend(json.loads(Path(p).read_text())[key])
valid=[c for c in checks if all(qualifies(m)for m in c['metrics'].values())];winner=max(valid,key=lambda c:c['metrics']['60']['phase_aligned_base_speed_m_s']);baseparams=dict(winner['source']['parameters']);baseparams.setdefault('pattern','crawl')
write(out/'manifest.json',dict(model_id=profile['model_id'],base_parameters=baseparams,paired_slews_rad_s=[1,1.5,2],duration_s=18,settle_s=3,local_budget=12,seed=19332,runner_sha256=hashlib.sha256(Path('me193/sim/runner.py').read_bytes()).hexdigest(),motor_physics='Unchanged6Vtorque-speed envelope'))
records=[]
def evaluate(params,cap,path):
 if path.exists():return json.loads(path.read_text())
 try:
  g=make_quadruped_gait(profile,**params);g['metadata']['target_slew_rad_s']=cap;g['metadata']['paddle_slew_rad_s']=cap;m=run_trial(g,model,duration=18,settle=3,paddle_slew_rad_s=cap);r=dict(parameters=params,gait=g,cap_rad_s=cap,metrics=m,qualified=qualifies(m),score=score(m),invalid=False)
 except ValueError as e:r=dict(parameters=params,cap_rad_s=cap,invalid=True,error=str(e))
 write(path,r);return r
for cap in (1.,1.5,2.):
 r=evaluate(baseparams,cap,out/f'paired_{cap}.json');records.append(r);print('paired',cap,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),flush=True)
valid=[r for r in records if not r['invalid'] and r['qualified']];best=max(valid,key=lambda r:r['score']);cap=best['cap_rad_s'];center=dict(best['parameters']);bestscore=best['score'];rng=np.random.default_rng(19332)
for i in range(12):
 params=dict(center)
 for n,sd,lo,hi in [('frequency_hz',.08,.25,.95),('lift_m',.004,.006,.04),('duty_factor',.025,.75,.90),('stroke_m',.004,.04,.115),('stance_z_m',.002,-.175,-.135),('left_stroke_scale',.035,.8,1.4)]:params[n]=float(np.clip(rng.normal(params[n],sd),lo,hi))
 r=evaluate(params,cap,out/f'local_{i:02d}.json');records.append(r)
 if not r['invalid'] and r['score']>bestscore:center=params;bestscore=r['score']
 print('local',i,cap,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),r.get('error'),flush=True)
valid=sorted([r for r in records if not r['invalid']],key=lambda r:(r['qualified'],r['score']),reverse=True)[:3];verified=[]
for i,r in enumerate(valid):
 metrics={}
 for t in (30,60):
  folder=out/f'candidate_{i}_{t}s'
  if (folder/'metrics.json').exists():m=json.loads((folder/'metrics.json').read_text())
  else:m=run_trial(r['gait'],model,duration=t,settle=5,paddle_slew_rad_s=r['cap_rad_s'],record_dir=folder)
  metrics[str(t)]=m;print('verification',i,t,m['speed_cm_s'],qualifies(m),flush=True)
 verified.append(dict(source=r,metrics=metrics,qualified=all(qualifies(m)for m in metrics.values())))
write(out/'summary.json',dict(base_winner=winner,verified=verified))

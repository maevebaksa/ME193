"""Bounded local refinement of the corrected passive-foot crawl."""
import sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_quadruped_study import score,qualifies,write
out=Path('artifacts/cad_quadruped_passive/refinement');out.mkdir(parents=True,exist_ok=True)
p=json.loads(Path('models/cad_passive/profile.json').read_text());seed=json.loads(Path('artifacts/cad_quadruped_passive/optimization/random_1_00.json').read_text())
names=list(seed['parameters']);center=np.array(list(seed['parameters'].values()));low=np.array([.25,.04,.006,.78,.17,-.13,.85]);high=np.array([.7,.085,.023,.92,.21,-.08,1.25]);spread=np.array([.08,.009,.003,.02,.008,.008,.07]);rng=np.random.default_rng(1934)
f={x+'_foot':[.8,.005,.0001] for x in ('fl','fr','rl','rr')};records=[];bestscore=score(seed['metrics'])
for i in range(24):
 x=np.clip(rng.normal(center,spread),low,high);params=dict(zip(names,map(float,x)));path=out/f'trial_{i:02d}.json'
 if path.exists():r=json.loads(path.read_text())
 else:
  try:
   g=make_quadruped_gait(p,pattern='crawl',**params);m=run_trial(g,'models/cad_passive/robot.xml',duration=18,settle=3,pad_friction=f);r=dict(parameters=params,gait=g,metrics=m,score=score(m),qualified=qualifies(m),invalid=False)
  except ValueError as e:r=dict(parameters=params,invalid=True,error=str(e))
  write(path,r)
 records.append(r)
 if not r['invalid'] and r['score']>bestscore:center=x;bestscore=r['score']
 print(i,r.get('metrics',{}).get('phase_aligned_base_speed_m_s'),r.get('qualified'),flush=True)
valid=sorted([r for r in records if not r['invalid']],key=lambda r:(r['qualified'],r['score']),reverse=True)[:3]
checks=[]
for i,r in enumerate(valid):
 metrics={}
 for duration in (30,60):
  folder=out/f'candidate_{i}_{duration}s'
  if (folder/'metrics.json').exists():m=json.loads((folder/'metrics.json').read_text())
  else:m=run_trial(r['gait'],'models/cad_passive/robot.xml',duration=duration,settle=5,pad_friction=f,record_dir=folder)
  metrics[str(duration)]=m;print('verification',i,duration,m['phase_aligned_base_speed_m_s'],qualifies(m),flush=True)
 checks.append(dict(source=r,metrics=metrics,qualified=all(qualifies(m) for m in metrics.values())))
write(out/'summary.json',dict(seed=1934,budget=24,candidates=checks))

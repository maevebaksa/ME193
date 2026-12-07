"""Compact trot/high-lift screens and seeded local refinement on bracket-v3."""
import sys,json,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_quadruped_study import qualifies as base_qualifies,write
out=Path('artifacts/cad_quadruped_bracket/refinement');out.mkdir(parents=True,exist_ok=True);profile=json.loads(Path('models/cad_bracket/profile.json').read_text());model='models/cad_bracket/robot.xml'
def qualifies(m):return base_qualifies(m) and m['feet_never_inverted']
def score(m):return m['phase_aligned_base_speed_m_s']-.035*abs(math.radians(m['final_heading_change_deg']))-.5*abs(m['lateral_displacement_m'])/m['measured_interval_s']-1.*(m['fallen'] or not m['feet_never_inverted'])-10*max(0.,.02-m['minimum_joint_limit_margin_rad'])
def evaluate(params,path):
 if path.exists():return json.loads(path.read_text())
 try:
  g=make_quadruped_gait(profile,**params);m=run_trial(g,model,duration=18,settle=3);r=dict(parameters=params,gait=g,metrics=m,score=score(m),qualified=qualifies(m),invalid=False)
 except ValueError as e:r=dict(parameters=params,error=str(e),invalid=True)
 write(path,r);return r
screens=[]
for freq in (.4,.65):
 for duty in (.6,.7):screens.append(dict(pattern='trot',frequency_hz=freq,stroke_m=.045,lift_m=.025,duty_factor=duty,front_x_m=.15,rear_x_m=-.08,stance_z_m=-.17,left_stroke_scale=1.,rear_stroke_scale=1.))
for freq in (.4,.6):screens.append(dict(pattern='trot',frequency_hz=freq,stroke_m=.065,lift_m=.025,duty_factor=.65,front_x_m=.17,rear_x_m=-.1,stance_z_m=-.17,left_stroke_scale=1.,rear_stroke_scale=1.))
for lift in (.025,.04):
 for z in (-.16,-.17):screens.append(dict(pattern='crawl',frequency_hz=.45,stroke_m=.07,lift_m=lift,duty_factor=.8,front_x_m=.185,rear_x_m=-.115,stance_z_m=z,left_stroke_scale=1.2,rear_stroke_scale=1.))
for z in (-.155,-.165):screens.append(dict(pattern='crawl',frequency_hz=.5165777729376466,stroke_m=.09361919632508323,lift_m=.008,duty_factor=.8428015202205242,front_x_m=.17,rear_x_m=-.13129091799252962,left_stroke_scale=1.3,stance_z_m=z,rear_stroke_scale=1.0623503161468264))
records=[]
for i,params in enumerate(screens):
 r=evaluate(params,out/f'screen_{i:02d}.json');records.append(r);print('screen',i,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),r.get('error'),flush=True)
original=[json.loads(p.read_text()) for p in Path('artifacts/cad_quadruped_bracket/optimization').glob('*_??.json')];valid=[r for r in original+records if not r['invalid'] and r['qualified']];best=max(valid,key=lambda r:r['score']);params=dict(best['parameters']);pattern=params.pop('pattern','crawl');names=['frequency_hz','stroke_m','lift_m','duty_factor','front_x_m','rear_x_m','left_stroke_scale','stance_z_m','rear_stroke_scale'];defaults=dict(left_stroke_scale=1.,rear_stroke_scale=1.,stance_z_m=-.15);defaults.update(params);center=np.array([defaults[n]for n in names]);low=np.array([.25,.035,.008,.75 if pattern=='crawl' else .5,.14,-.15,.75,-.18,.7]);high=np.array([.9,.115,.05,.9 if pattern=='crawl' else .75,.22,-.065,1.4,-.13,1.3]);spread=np.array([.07,.006,.004,.018,.006,.008,.045,.004,.045]);rng=np.random.default_rng(19331);bestscore=best['score']
write(out/'refinement_manifest.json',dict(seed=19331,screen_count=len(screens),refinement_count=24,selected_pattern=pattern,initial_parameters=defaults,low=low.tolist(),high=high.tolist(),names=names))
for i in range(24):
 x=np.clip(rng.normal(center,spread),low,high);params=dict(zip(names,map(float,x)));params['pattern']=pattern;r=evaluate(params,out/f'trial_{i:02d}.json');records.append(r)
 if not r['invalid'] and r['score']>bestscore:center=x;bestscore=r['score']
 print('local',i,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),r.get('error'),flush=True)
valid=sorted([r for r in records if not r['invalid']],key=lambda r:(r['qualified'],r['score']),reverse=True)[:4];checks=[]
for i,r in enumerate(valid):
 metrics={}
 for t in (30,60):
  folder=out/f'candidate_{i}_{t}s'
  if (folder/'metrics.json').exists():m=json.loads((folder/'metrics.json').read_text())
  else:m=run_trial(r['gait'],model,duration=t,settle=5,record_dir=folder)
  metrics[str(t)]=m;print('verification',i,t,m['speed_cm_s'],qualifies(m),flush=True)
 checks.append(dict(source=r,metrics=metrics,qualified=all(qualifies(m) for m in metrics.values())))
write(out/'summary.json',dict(candidates=checks))

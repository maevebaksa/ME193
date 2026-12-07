"""Seeded all-grippy four-leg optimization with exact CAD passive stops."""
import argparse,sys,json,hashlib,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_quadruped_study import qualifies as old_qualifies,write
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--out',default='artifacts/cad_quadruped_bracket',help='Use a fresh directory to reproduce without replacing archived evidence')
parser.add_argument('--model-dir',default='models/cad_bracket')
args=parser.parse_args();out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
profile_path=Path(args.model_dir)/'profile.json';profile=json.loads(profile_path.read_text());model=str(Path(args.model_dir)/'robot.xml')
def qualifies(m):return old_qualifies(m) and m.get('feet_never_inverted',False)
def score(m):
 return m['phase_aligned_base_speed_m_s']-.035*abs(math.radians(m['final_heading_change_deg']))-.5*abs(m['lateral_displacement_m'])/m['measured_interval_s']-1.*(m['fallen'] or not m.get('feet_never_inverted',False))-10*max(0.,.02-m['minimum_joint_limit_margin_rad'])
seed=json.loads(Path('artifacts/cad_quadruped_passive/refinement/trial_09.json').read_text())['parameters'];seed.update(stance_z_m=-.15,rear_stroke_scale=1.)
names=['frequency_hz','stroke_m','lift_m','duty_factor','front_x_m','rear_x_m','left_stroke_scale','stance_z_m','rear_stroke_scale'];center0=np.array([seed[n] for n in names]);low=np.array([.30,.055,.008,.75,.17,-.15,.8,-.17,.7]);high=np.array([.85,.105,.04,.9,.22,-.085,1.3,-.13,1.2]);spread0=np.array([.09,.009,.005,.025,.008,.01,.07,.006,.07]);rng=np.random.default_rng(193);records=[];results=[]
manifest=dict(model_id=profile['model_id'],model_sha256=hashlib.sha256(Path(model).read_bytes()).hexdigest(),profile_sha256=hashlib.sha256(profile_path.read_bytes()).hexdigest(),runner_sha256=hashlib.sha256(Path('me193/sim/runner.py').read_bytes()).hexdigest(),generator_sha256=hashlib.sha256(Path('me193/sim/quadruped.py').read_bytes()).hexdigest(),methods=['random','hillclimb','cem'],seeds=[0,1,2],evaluations_per_seed=8,duration=18,settle=3,all_foot_friction=.8,slew_rad_s=1.,parameters=names,bounds=[low.tolist(),high.tolist()],starting_parameters=seed)
if (out/'study_manifest.json').exists() and json.loads((out/'study_manifest.json').read_text())!=manifest:raise RuntimeError('Study inputs changed; do not mix cached results')
write(out/'study_manifest.json',manifest)
for method in ('random','hillclimb','cem'):
 for number in (0,1,2):
  rng=np.random.default_rng(number+19300);center=center0.copy();spread=spread0.copy();best=None;bestscore=-1e6;speed=-1e6;history=[];population=[]
  for i in range(8):
   x=(center0.copy() if i==0 else np.clip(rng.normal(center,spread),low,high)) if method!='random' else np.clip(rng.normal(center0,spread0*1.8),low,high)
   params=dict(zip(names,map(float,x)));folder=out/'optimization';folder.mkdir(exist_ok=True);path=folder/f'{method}_{number}_{i:02d}.json'
   if path.exists():r=json.loads(path.read_text())
   else:
    try:
     g=make_quadruped_gait(profile,**params);m=run_trial(g,model,duration=18,settle=3);r=dict(parameters=params,gait=g,metrics=m,score=score(m),qualified=qualifies(m),invalid=False)
    except ValueError as e:r=dict(parameters=params,error=str(e),invalid=True)
    write(path,r)
   records.append(r)
   if not r['invalid']:
    population.append((r['score'],x.copy()))
    if r['score']>bestscore:
     best=r;bestscore=r['score']
     if method=='hillclimb':center=x.copy()
    if r['qualified']:speed=max(speed,r['metrics']['phase_aligned_base_speed_m_s'])
   history.append(dict(iteration=i+1,best_speed_m_s=None if speed==-1e6 else speed,best_score=None if best is None else bestscore,invalid=r['invalid']))
   if method=='cem' and (i+1)%4==0 and population:
    elite=np.array([v for _,v in sorted(population,key=lambda v:v[0],reverse=True)[:2]]);center=elite.mean(0);spread=np.maximum(elite.std(0),spread0*.35);population=[]
   print(method,number,i,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),r.get('error'),flush=True)
  result=dict(method=method,seed=number,best=best,history=history);results.append(result);write(folder/f'{method}_{number}_summary.json',result)
valid=sorted([r for r in records if not r['invalid']],key=lambda r:(r['qualified'],r['score']),reverse=True);unique=[]
for r in valid:
 if all(r['parameters']!=v['parameters'] for v in unique):unique.append(r)
 if len(unique)==4:break
checks=[]
for i,r in enumerate(unique):
 metrics={}
 for t in (30,60):
  folder=out/f'candidate_{i}_{t}s'
  if (folder/'metrics.json').exists():m=json.loads((folder/'metrics.json').read_text())
  else:m=run_trial(r['gait'],model,duration=t,settle=5,record_dir=folder)
  metrics[str(t)]=m;print('verification',i,t,m['speed_cm_s'],qualifies(m),flush=True)
 checks.append(dict(source=r,metrics=metrics,qualified=all(qualifies(m) for m in metrics.values())))
write(out/'search_summary.json',dict(manifest=manifest,verified=checks))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axes=plt.subplots(1,3,figsize=(14,4),sharey=True)
for ax,method in zip(axes,('random','hillclimb','cem')):
 arr=np.array([[float('nan') if h['best_speed_m_s'] is None else h['best_speed_m_s']*100 for h in r['history']] for r in results if r['method']==method]);x=np.arange(1,9);mean=np.nanmean(arr,axis=0);sd=np.nanstd(arr,axis=0);ax.plot(x,mean);ax.fill_between(x,mean-sd,mean+sd,alpha=.2);ax.set(title=method,xlabel='Evaluation');ax.grid(alpha=.2)
axes[0].set_ylabel('Best upright, non-inverted base speed (cm/s)\nMean +/- SD across3seeds');fig.tight_layout();fig.savefig(out/'learning_curves.png',dpi=170)

# Uniform zero convention for no feasible candidate yet, with raw source histories.
import runpy
runpy.run_path('scripts/plot_bracket_search.py',run_name='__main__')

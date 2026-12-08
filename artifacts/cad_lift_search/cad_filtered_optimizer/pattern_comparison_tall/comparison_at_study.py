"""Paired-frequency crawl/trot check and an explicitly separate trot CEM refinement."""
from pathlib import Path
import sys,json,hashlib,math,argparse,copy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_lift_screen import qualifies
from scripts.run_quadruped_study import write

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--stance-z',type=float);parser.add_argument('--suffix',default='');args=parser.parse_args()
 root=Path('artifacts/cad_lift_search/cad_filtered_optimizer');reference=json.loads((root/'optimizer_selection.json').read_text())['winner'];base=copy.deepcopy(reference['source']['parameters']);profile=json.loads(Path('models/cad_clearance/profile.json').read_text());out=root/('pattern_comparison'+args.suffix);out.mkdir(exist_ok=True)
 if args.stance_z is not None:base['stance_z_m']=args.stance_z
 manifest=dict(stance_z_override_m=args.stance_z,reference_gait_sha256=hashlib.sha256(json.dumps(reference['source']['gait'],sort_keys=True).encode()).hexdigest(),frequencies_hz=[.8,1.,1.2],crawl_duty=base['duty_factor'],trot_duty=.65,seed=19367,cem_physics_budget=12,source_files={},initial_sole_clearance_m=.003,target_slew_rad_s=5,settle_s=3,measurement='Whole requested cycles, at least12seconds',nominal_physics_unchanged=True,model_sha256=hashlib.sha256(Path('models/cad_clearance/robot.xml').read_bytes()).hexdigest(),profile_sha256=hashlib.sha256(Path('models/cad_clearance/profile.json').read_bytes()).hexdigest())
 archives={}
 for file,name in [('me193/sim/runner.py','runner_at_study.py'),('me193/sim/clearance.py','clearance_at_study.py'),('me193/sim/quadruped.py','generator_at_study.py'),(__file__,'comparison_at_study.py')]:
  b=Path(file).read_bytes();manifest['source_files'][str(file)]=hashlib.sha256(b).hexdigest();archives[name]=b
 if(out/'manifest.json').exists() and json.loads((out/'manifest.json').read_text())!=manifest:raise ValueError('Comparison inputs changed; preserve this directory and choose a new one')
 write(out/'manifest.json',manifest)
 for name,data in archives.items():(out/name).write_bytes(data)
 def evaluate(params,path):
  if path.exists():return json.loads(path.read_text())
  try:g=make_quadruped_gait(profile,**params)
  except ValueError as e:r=dict(invalid=True,error=str(e),parameters=params);write(path,r);return r
  g['metadata'].update(target_slew_rad_s=5.,paddle_slew_rad_s=5.);duration=3+math.ceil(12*params['frequency_hz'])/params['frequency_hz']+.004
  m=run_trial(g,'models/cad_clearance/robot.xml',duration=duration,settle=3,paddle_slew_rad_s=5,initial_sole_clearance_m=.003);q=qualifies(m);r=dict(parameters=params,gait=g,metrics=m,qualified=q,score=m['speed_m_s']if q else-1.,invalid=False,attribution='Paired post-optimizer family/frequency comparison at fixed optimized posture')
  write(path,r);return r
 screens=[]
 for pattern in ('crawl','trot'):
  for frequency in (.8,1.,1.2):
   p=dict(base,pattern=pattern,frequency_hz=frequency)
   if pattern=='trot':p.update(duty_factor=.65,phase_offsets={'fl':0.,'rr':0.,'fr':.5,'rl':.5})
   r=evaluate(p,out/f'{pattern}_{frequency}.json');screens.append(r);print('Pattern',pattern,frequency,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),r.get('error'),flush=True)
 write(out/'paired_screen.json',screens)
 trot=[r for r in screens if not r['invalid']and r['parameters']['pattern']=='trot'and r['qualified']];records=[]
 threshold=reference['source']['metrics']['speed_m_s'];best=max(trot,key=lambda r:r['score'])if trot else None
 if best is not None and best['score']>threshold:
  bounds=[('stroke_m',.08,.16),('frequency_hz',.7,1.4),('lift_m',.02,.05),('duty_factor',.55,.75)];lo=np.array([b[1]for b in bounds]);hi=np.array([b[2]for b in bounds]);span=hi-lo;rng=np.random.default_rng(19367);center=np.array([best['parameters'][b[0]]for b in bounds]);sd=span*.16;population=[];history=[best['score']];attempt=0
  while len(records)<12:
   if attempt>=3000:raise RuntimeError('Excessive infeasible CEM proposals')
   x=np.clip(rng.normal(center,sd),lo,hi);p=dict(best['parameters']);p.update({b[0]:float(v)for b,v in zip(bounds,x)});r=evaluate(p,out/f'cem_proposal_{attempt:03d}.json');attempt+=1
   if r['invalid']:continue
   r.update(attribution='Post-optimizer trot CEM refinement, seed19367, twelve physics evaluations',optimizer_method='trot_cem',optimizer_seed=19367,iteration=len(records)+1);records.append(r);population.append((x,r['score']))
   if r['score']>best['score']:best=r
   history.append(best['score'])
   if len(population)==6:
    elite=np.array([v[0]for v in sorted(population+[(np.array([best['parameters'][b[0]]for b in bounds]),best['score'])],key=lambda v:v[1],reverse=True)[:3]]);center=elite.mean(axis=0);sd=np.maximum(elite.std(axis=0),span*.035);population=[]
   write(out/'cem_progress.json',dict(completed=len(records),attempts=attempt,history_m_s=history,bounds=bounds,rng_state=rng.bit_generator.state,best=best));print('Trot CEM',len(records),r['metrics']['speed_cm_s'],r['qualified'],'best',best['score']*100,flush=True)
  import matplotlib
  matplotlib.use('Agg')
  import matplotlib.pyplot as plt
  fig,ax=plt.subplots(figsize=(8,4.5));ax.plot(range(len(history)),np.array(history)*100,marker='o');ax.set(xlabel='New CEM evaluations (0 = paired-screen winner)',ylabel='Best qualified COM speed (cm/s)',title='Separate trot refinement: seed19367; unchanged nominal6V physics');ax.grid(alpha=.25);fig.tight_layout();fig.savefig(out/'trot_cem_learning_curve.png',dpi=170);plt.close(fig)
 candidates=[r for r in screens+records if not r['invalid']and r['qualified']];verified=[]
 for i,source in enumerate(sorted(candidates,key=lambda r:r['score'],reverse=True)[:2]):
  if source['score']<=threshold:continue
  checks={};dirs={}
  for duration in (30,60):
   folder=out/f'candidate_{i}_{duration}s';dirs[str(duration)]=str(folder)
   if(folder/'metrics.json').exists():assert json.loads((folder/'gait.json').read_text())==source['gait'];m=json.loads((folder/'metrics.json').read_text())
   else:m=run_trial(source['gait'],'models/cad_clearance/robot.xml',duration=duration,settle=5,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,record_dir=folder)
   checks[str(duration)]=m;print('Pattern long',i,duration,m['speed_cm_s'],qualifies(m),flush=True)
  verified.append(dict(source=source,metrics=checks,evidence_directories=dirs,qualified=all(qualifies(m)for m in checks.values())))
 write(out/'summary.json',dict(reference=reference,screens=screens,cem_records=records,verified=verified,comparison_scope='Paired frequency and fixed posture; crawl and trot have explicitly different duty and phase schedules. Separate from the locked216-evaluation method comparison.'))

if __name__=='__main__':main()

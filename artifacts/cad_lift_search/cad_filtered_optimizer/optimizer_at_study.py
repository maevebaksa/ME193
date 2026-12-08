"""Equal-budget seeded large-stride optimizers, with measured clearance gates."""
from pathlib import Path
import sys,json,hashlib,math,copy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_lift_screen import qualifies
from scripts.run_quadruped_study import write,qualifies as direction_ok

OUT=Path('artifacts/cad_lift_search/cad_filtered_optimizer')
MODEL='models/cad_clearance/robot.xml'
BOUNDS=[('stroke_m',.04,.16),('frequency_hz',.3,1.2),('lift_m',.02,.06),('duty_factor',.75,.88),('front_x_m',.14,.22),('rear_x_m',-.22,-.10),('stance_z_m',-.225,-.18),('weight_shift_x_m',0,.055),('weight_shift_roll_rad',0,.08),('weight_shift_lead_cycles',-.03,.08)]

def main():
 OUT.mkdir(parents=True,exist_ok=True)
 profile=json.loads(Path('models/cad_clearance/profile.json').read_text())
 seed=json.loads(Path('artifacts/cad_lift_search/large_stride/seed_verification.json').read_text())['source']['parameters']
 hashes={}
 for source,name in [('me193/sim/runner.py','runner_at_study.py'),('me193/sim/clearance.py','clearance_at_study.py'),('me193/sim/quadruped.py','generator_at_study.py'),(__file__,'optimizer_at_study.py')]:
  data=Path(source).read_bytes();hashes[str(source)]=hashlib.sha256(data).hexdigest()
  target=OUT/name
  if target.exists() and target.read_bytes()!=data:raise ValueError('Source changed; use a separate study directory: '+source)
  target.write_bytes(data)
 manifest=dict(sources=hashes,model_sha256=hashlib.sha256(Path(MODEL).read_bytes()).hexdigest(),profile_sha256=hashlib.sha256(Path('models/cad_clearance/profile.json').read_bytes()).hexdigest(),model_id=profile['model_id'],methods=['random','hillclimb','cem'],seeds=[0,1,2],posture_proposals=12,family_proposals=12,initial_evaluations_per_run=12,maximum_evaluations_per_run=24,shared_warm_start_separate_from_budget=True,bounds=BOUNDS,objective='Signed whole-body COM speed, only after direction, active margin, no inversion, no fall and measured all-foot clearance qualification',target_slew_rad_s=5,initial_sole_clearance_m=.003,settle_s=3,window='ceil(12*frequency)/frequency seconds plus 0.004 s; at least twelve seconds, whole nominal cycles',extension_rule='Extend every method/seed to 24 if global qualified best improved >1% over iterations 10-12',nominal_motor_physics='Unchanged 6V envelope; no strengthened actuator or widened active limits')
 write(OUT/'manifest.json',manifest)
 def evaluate(params,path):
  if path.exists():return json.loads(path.read_text())
  try:g=make_quadruped_gait(profile,**params)
  except ValueError as e:
   r=dict(parameters=params,invalid=True,error=str(e));write(path,r);return r
  g['metadata'].update(target_slew_rad_s=5.,paddle_slew_rad_s=5.)
  duration=3+math.ceil(12*params['frequency_hz'])/params['frequency_hz']+.004
  m=run_trial(g,MODEL,duration=duration,settle=3,paddle_slew_rad_s=5,initial_sole_clearance_m=.003)
  q=qualifies(m);direction=direction_ok(m)and m['feet_never_inverted']
  r=dict(parameters=params,gait=g,metrics=m,qualified=q,direction_qualified=direction,score=m['speed_m_s'] if q else (-1.+.01*min(v['cycle_fraction']for v in m['foot_lift']['legs'].values())-.01*float(m['fallen'])-.01*float(not m['feet_never_inverted'])-.001*max(0,20-m['minimum_joint_limit_margin_rad']*1000)),invalid=False,duration_s=duration)
  write(path,r);return r
 seed=dict(seed,front_x_m=.17,rear_x_m=-.18,stance_z_m=-.21,stroke_m=.09,frequency_hz=.8)
 warm=evaluate(seed,OUT/'warm_start.json')
 screens=[]
 for z in (-.20,-.21):
  for stroke in (.09,.12):
   for frequency in (.6,.8,1.):
    p=dict(seed,stance_z_m=z,stroke_m=stroke,frequency_hz=frequency)
    r=evaluate(p,OUT/f'posture_{z}_{stroke}_{frequency}.json');screens.append(r)
    print('posture',z,stroke,frequency,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),r.get('error'),flush=True)
 patterns=[('other_crawl','crawl',{'fl':0,'rr':.25,'fr':.5,'rl':.75}),('trot','trot',{'fl':0,'rr':0,'fr':.5,'rl':.5}),('bound','trot',{'fl':0,'fr':0,'rl':.5,'rr':.5}),('pace','trot',{'fl':0,'rl':0,'fr':.5,'rr':.5})]
 for family,pattern,phases in patterns:
  for k,(fx,rx,z,stroke,lift) in enumerate([(.17,-.18,-.21,.09,.037),(.15,-.16,-.21,.06,.04),(.19,-.20,-.20,.09,.035)]):
   p=dict(seed,pattern=pattern,phase_offsets=phases,duty_factor=.78 if pattern=='crawl' else .65,front_x_m=fx,rear_x_m=rx,stance_z_m=z,stroke_m=stroke,lift_m=lift,frequency_hz=.6)
   r=evaluate(p,OUT/f'family_{family}_{k}.json');screens.append(r)
   print('family',family,k,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),r.get('error'),flush=True)
 write(OUT/'family_screen.json',screens)
 # Select by qualified COM speed; the proven wave crawl remains a common warm start if other families fail.
 candidates=[r for r in [warm]+screens if not r['invalid']]
 warm=max(candidates,key=lambda r:r['score']);seed=warm['parameters']
 bounds=copy.deepcopy(BOUNDS)
 if seed['pattern']=='trot':bounds[3]=('duty_factor',.5,.8)
 lo=np.array([b[1]for b in bounds]);hi=np.array([b[2]for b in bounds]);span=hi-lo
 center=np.array([seed[b[0]]for b in bounds]);runs={};records=[]
 for method in manifest['methods']:
  for s in manifest['seeds']:
   runs[f'{method}_{s}']=dict(method=method,seed=s,rng=np.random.default_rng(193000+s),best=warm,center=center.copy(),sd=span*.18,population=[],history=[max(0,warm['score'])],trials=[],attempts=0)
 def checkpoint():
  histories={name:r['history']for name,r in runs.items()}
  best=max([warm]+records,key=lambda r:r.get('score',-1))
  write(OUT/'progress.json',dict(completed_physics_evaluations=sum(len(r['trials'])for r in runs.values()),invalid_proposals=sum(r['attempts']-len(r['trials'])for r in runs.values()),run_counts={n:len(r['trials'])for n,r in runs.items()},best_qualified_cm_s=100*max(0,best['score']),best_parameters=best['parameters'],histories_m_s=histories))
  write(OUT/'best_so_far.json',best)
  fig,ax=plt.subplots(figsize=(9,5))
  for method in manifest['methods']:
   arrays=[runs[f'{method}_{s}']['history']for s in manifest['seeds']];n=min(map(len,arrays));a=np.array([v[:n]for v in arrays])*100
   ax.errorbar(range(n),a.mean(axis=0),yerr=a.std(axis=0),capsize=2,label=method)
  ax.set(xlabel='Exploratory physics evaluations (0 = common warm start)',ylabel='Best qualified COM speed (cm/s)',title='True foot-lifting optimization: mean ± SD, three seeds')
  ax.legend();ax.grid(alpha=.25);fig.tight_layout();fig.savefig(OUT/'learning_curves.png',dpi=160);plt.close(fig)
 checkpoint()
 target=12
 for iteration in range(24):
  if iteration==12:
   old=max(r['history'][9]for r in runs.values());new=max(r['history'][12]for r in runs.values());extend=new>old*1.01
   write(OUT/'extension_decision.json',dict(best_at9=old,best_at12=new,extended=extend,rule=manifest['extension_rule']))
   if not extend:break
   target=24
  for name,state in runs.items():
   method=state['method'];rng=state['rng'];runfolder=OUT/name;runfolder.mkdir(exist_ok=True)
   while True:
    attempt=state['attempts'];state['attempts']+=1
    if attempt>3000:raise RuntimeError('Excessive invalid IK proposals')
    if method=='random':x=rng.uniform(lo,hi)
    elif method=='hillclimb':x=np.clip(rng.normal(np.array([state['best']['parameters'][b[0]]for b in bounds]),span*.10),lo,hi)
    else:x=np.clip(rng.normal(state['center'],state['sd']),lo,hi)
    p=dict(seed);p.update({b[0]:float(v)for b,v in zip(bounds,x)})
    r=evaluate(p,runfolder/f'proposal_{attempt:04d}.json')
    if r['invalid']:continue
    r['proposal_index']=attempt;r['iteration']=iteration+1;r['optimizer_method']=method;r['optimizer_seed']=state['seed']
    state['trials'].append(r);records.append(r);state['population'].append((x,r['score']))
    if r['score']>state['best']['score']:state['best']=r
    state['history'].append(max(0,state['best']['score']))
    if method=='cem'and len(state['population'])==6:
     pool=state['population']+[(np.array([state['best']['parameters'][b[0]]for b in bounds]),state['best']['score'])]
     elite=np.array([z[0]for z in sorted(pool,key=lambda z:z[1],reverse=True)[:3]])
     state['center']=elite.mean(axis=0);state['sd']=np.maximum(elite.std(axis=0),span*.035);state['population']=[]
    write(runfolder/'checkpoint.json',dict(method=method,seed=state['seed'],completed=len(state['trials']),attempts=state['attempts'],rng_state=rng.bit_generator.state,center=state['center'].tolist(),sd=state['sd'].tolist(),history=state['history'],best=state['best'],trial_proposals=[v['proposal_index']for v in state['trials']]))
    print(name,iteration+1,'/',target,r['metrics']['speed_cm_s'],r['qualified'],'best',100*state['best']['score'],flush=True)
    checkpoint();break
 write(OUT/'summary.json',dict(selected_family=seed,bounds=bounds,physics_evaluations=sum(len(r['trials'])for r in runs.values()),runs={n:dict(history=r['history'],best=r['best'],attempts=r['attempts'])for n,r in runs.items()},qualified_candidates=sorted([r for r in [warm]+records if r['qualified']],key=lambda r:r['score'],reverse=True)[:12],fastest_nonlifting=sorted([r for r in records if r['direction_qualified']and not r['qualified']],key=lambda r:r['metrics']['speed_m_s'],reverse=True)[:5]))

if __name__=='__main__':main()

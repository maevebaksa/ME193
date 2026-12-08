"""Independently reconstruct archived strict CEM/hill RNG and scoring; never run physics."""
import argparse,copy,hashlib,json,math,sys
from pathlib import Path,PureWindowsPath
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from me193.sim.turning_v2 import make_turn

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text(encoding='utf-8'))
def resolve_archived_source(value,root=ROOT):
 """Resolve repository evidence after relocation, without trusting an old host path."""
 root=Path(root).resolve();normalized=str(value).replace('\\','/');windows=PureWindowsPath(str(value))
 if windows.is_absolute() or normalized.startswith('/'):
  parts=normalized.split('/')
  if parts.count('artifacts')!=1:raise ValueError('Archived absolute source lacks unique repository artifacts suffix')
  parts=parts[parts.index('artifacts'):]
 else:parts=normalized.split('/')
 if any(p in ('..','') for p in parts):raise ValueError('Unsafe archived evidence path')
 candidate=(root/Path(*parts)).resolve()
 if not candidate.is_relative_to(root) or not parts or parts[0]!='artifacts':raise ValueError('Source must remain in repository artifacts')
 return candidate

def check_path_portability():
 import tempfile
 with tempfile.TemporaryDirectory(prefix='me193_audit_path_') as temporary:
  relocated=Path(temporary)/'relocated_repository';relocated.mkdir()
  expected=relocated/'artifacts/cad_turn_optimization/right_seed19381/best.json'
  mapped=resolve_archived_source(r'C:\old\workspace\artifacts\cad_turn_optimization\right_seed19381\best.json',relocated)
  assert mapped==expected.resolve()
  for unsafe in (r'C:\old\artifacts\..\secret.json',r'C:\old\not_repository\best.json'):
   try:resolve_archived_source(unsafe,relocated)
   except ValueError:pass
   else:raise AssertionError('Unsafe relocation path accepted')
 return True
def equal(a,b,path=''):
 if isinstance(a,dict):
  assert isinstance(b,dict) and a.keys()==b.keys(),path
  for k in a:equal(a[k],b[k],path+'/'+k)
 elif isinstance(a,list):
  assert isinstance(b,list) and len(a)==len(b),path
  for i,(x,y) in enumerate(zip(a,b)):equal(x,y,path+'/'+str(i))
 elif isinstance(a,(int,float)) and not isinstance(a,bool):assert math.isclose(a,b,rel_tol=1e-12,abs_tol=1e-12),path
 else:assert a==b,path

def score(m,direction,limit):
 yaw=(1 if direction=='left' else -1)*m['unwrapped_heading_change_deg'];t=m['measured_interval_s'];rate=yaw/t
 x=m['stability']['max_com_excursion_m'];margin=m['minimum_joint_limit_margin_rad'];tilt=m['maximum_body_tilt_deg'];contact=m['stability']['nonfoot_ground_contact_steps']
 gates=dict(no_fall=not m['fallen'],feet_upright=m['feet_never_inverted'],joint_clearance=margin>=.03,body_tilt=tilt<=10,
  foot_lift=m['foot_lift']['all_feet_lift'],correct_direction=yaw>3,enough_cycles=m['foot_lift']['complete_cycles']>=3,maximum_excursion=x<=limit,no_nonfoot_ground_contact=contact==0)
 v=dict(fall=20*float(m['fallen']),inversion=10*float(not m['feet_never_inverted']),joint=8*max(0,.03-margin)/.03,tilt=3*max(0,tilt-10)/10,
  excursion=4*max(0,x-limit)/limit,lift=2*float(np.mean([max(0,.9-leg['cycle_fraction'])/.9 for leg in m['foot_lift']['legs'].values()])),
  direction=2*max(0,3-yaw)/3,cycles=max(0,3-m['foot_lift']['complete_cycles']),nonfoot=10*contact/max(1,m['stability']['samples']))
 valid=all(gates.values())
 return dict(valid=valid,gates=gates,score=100+rate-10*x/t if valid else -1-sum(v.values()),violation_terms=v,
  signed_yaw_rate_deg_s=rate,max_com_excursion_m=x,net_com_translation_m=math.hypot(m['forward_displacement_m'],m['lateral_displacement_m']))

def audit_study(folder):
 manifest=read(folder/'manifest.json');profile=read(folder/'sources/models/cad_mass_v5/profile.json')
 current_drift=[]
 for name,digest in manifest['sources'].items():
  relative=Path(name.replace('\\','/'))
  assert not relative.is_absolute() and '..' not in relative.parts,'Unsafe archived source key'
  assert sha(folder/'sources'/relative)==digest,'Archived source hash '+name
  if sha(ROOT/relative)!=digest:current_drift.append(name)
 reuse_verified=[]
 reuse_path=folder/'warm_and_trial_reuse.json'
 if reuse_path.exists():
  reuse=read(reuse_path)
  for record in reuse['records']:
   source=ROOT/record['source'];target=ROOT/record['target'];assert sha(source)==record['sha256'],'Reused source hash mismatch'
   old,new=read(source),read(target)
   for key in ('parameters','gait','metrics','invalid_ik'):equal(old[key],new[key],'reused/'+key)
   reuse_verified.append({'source':record['source'],'target':record['target'],'kind':'optimizer' if target.name.startswith('proposal_') else 'warm','source_sha256':record['sha256']})
  oldmanifest=read(ROOT/'artifacts/cad_turn_v2/studies/right/manifest.json')
  for key,digest in manifest['sources'].items():
   if not key.endswith('optimize_turning_v2.py'):assert oldmanifest['sources'][key]==digest,'Reused physics inputs changed'
 # Regeneration uses current pure kinematics only when all its archived dependencies match.
 generation_files=('turning_v2.py','kinematics.py','shared.py','trajectory.py')
 assert not any(any(n.endswith(s) for s in generation_files) for n in current_drift),'Generator source drift'
 observed_hashes={};warm=[]
 def check(row,path,regenerate=True):
  observed_hashes[path.relative_to(ROOT).as_posix()]=sha(path)
  try:generated=make_turn(profile,row['parameters'],manifest['direction']) if regenerate else None
  except ValueError:
   assert row['invalid_ik'],'Archived IK rejection differs';return
  if regenerate:assert not row['invalid_ik'],'Archived rejection now succeeds'
  if row['invalid_ik']:return
  if regenerate:equal(generated,row['gait'],'gait')
  expected=score(row['metrics'],manifest['direction'],manifest['max_com_excursion_m'])
  for k,v in expected.items():equal(v,row[k],k)
 for spec in manifest['warm_specs']:
  path=folder/'warm'/(spec['name']+'.json')
  if not path.exists():return {'complete':False,'reason':'warm observations incomplete'}
  row=read(path);equal(row['parameters'],spec['parameters'])
  retarget=spec['name'].startswith('retargeted_')
  if 'source_path' in spec:
   source=resolve_archived_source(spec['source_path']);assert sha(source)==spec['source_sha256']
   if retarget:equal(read(source)['trajectory'],row['gait']['trajectory'],'retargeted warm trajectory')
  check(row,path,not retarget)
  if not row['invalid_ik']:warm.append(row)
 initial=max(warm,key=lambda r:r['score']);equal(initial,read(folder/'selected_warm_start.json'))
 names=list(manifest['bounds']);low=np.array([manifest['bounds'][k][0] for k in names]);high=np.array([manifest['bounds'][k][1] for k in names]);span=high-low
 states=[];physics_paths=[]
 for seed in manifest['seeds']:
  rng=np.random.default_rng(seed);best=copy.deepcopy(initial);center=np.clip([initial['parameters'][k] for k in names],low,high)
  sigma=np.full(len(names),.18)*span;population=[];hill_sigma=.10;attempt=0;accepted=0;history=[];best_yaw=initial['signed_yaw_rate_deg_s'] if initial['valid'] else 0.
  snapshots={};finished=True
  for stage,budget in [('cem',manifest['cem_evaluations']),('hill',manifest['hill_evaluations'])]:
   for iteration in range(budget):
    while True:
     path=folder/f'seed_{seed}'/f'proposal_{attempt:04d}.json'
     if not path.exists():finished=False;break
     row=read(path);raw=rng.normal(center,sigma) if stage=='cem' else rng.normal([best['parameters'][k] for k in names],span*hill_sigma)
     vector=np.clip(raw,low,high);parameters=dict(initial['parameters']);parameters.update(zip(names,map(float,vector)))
     equal(parameters,row['parameters'],'proposal');equal(raw.tolist(),row['raw_proposal'],'raw RNG')
     assert (row['seed'],row['stage'],row['stage_iteration'],row['proposal_index'])==(seed,stage,iteration+1,attempt)
     attempt+=1;check(row,path)
     if row['invalid_ik']:continue
     physics_paths.append(path.relative_to(ROOT).as_posix());previous=best['score'];accepted+=1
     if row['score']>previous:best=row
     if row['valid']:best_yaw=max(best_yaw,row['signed_yaw_rate_deg_s'])
     history.append(dict(stage=stage,stage_iteration=iteration+1,physics_evaluation=accepted,proposal_index=attempt-1,score=row['score'],valid=row['valid'],yaw_rate=row['signed_yaw_rate_deg_s'],max_excursion=row['max_com_excursion_m'],best_score=best['score'],best_valid_yaw_rate=best_yaw))
     if stage=='cem':
      population.append((vector,row['score']))
      if len(population)==8:
       pool=population+[(np.array([best['parameters'][k] for k in names]),best['score'])]
       elites=np.asarray([v for v,s in sorted(pool,key=lambda item:item[1],reverse=True)[:3]])
       center=elites.mean(axis=0);sigma=np.maximum(elites.std(axis=0),.03*span);population=[]
     else:hill_sigma=float(np.clip(hill_sigma*(1.1 if row['score']>previous else .9),.025,.2))
     snapshots[accepted]=dict(history=copy.deepcopy(history),best=best,attempts=attempt,rng_state=copy.deepcopy(rng.bit_generator.state),center=center.tolist(),sigma=sigma.tolist(),population=[dict(parameters=v.tolist(),score=s) for v,s in population],hill_sigma=hill_sigma)
     break
    if not finished:break
   if not finished:break
  checkpoint=folder/f'seed_{seed}'/'checkpoint.json'
  checkpoint_verified=False
  if checkpoint.exists():
   saved=read(checkpoint);count=len(saved['history'])
   # A live checkpoint may advance after this read-only snapshot; audit only a captured common prefix.
   if count in snapshots:equal(saved,snapshots[count],'checkpoint');checkpoint_verified=True
   elif finished:raise AssertionError('Final checkpoint unavailable in reconstructed history')
  states.append({'seed':seed,'physics_calls':accepted,'ik_rejections':attempt-accepted,'complete':finished,'checkpoint_verified':checkpoint_verified,'history':history})
 complete=all(s['complete'] for s in states)
 if complete:
  assert all(s['checkpoint_verified'] for s in states)
  result=read(folder/'complete.json');assert result['optimizer_physics']==len(physics_paths)
  for state in states:equal(result['seed_results'][str(state['seed'])]['history'],state['history'])
 assert len(set(physics_paths))==len(physics_paths)
 return {'study':folder.relative_to(ROOT).as_posix(),'complete':complete,'warm_physics':len(warm),'optimizer_physics':len(physics_paths),'seeds':[{k:v for k,v in s.items() if k!='history'} for s in states],
  'source_hashes_verified':manifest['sources'],'current_source_drift':current_drift,'record_hashes':observed_hashes,'optimizer_call_paths':physics_paths,'reused_records_verified':reuse_verified}

def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--allow-incomplete',action='store_true');args=parser.parse_args()
 portability_passed=check_path_portability()
 studies=[audit_study(ROOT/'artifacts/cad_turn_v2/studies'/n) for n in ('left_strict','right_strict')]
 complete=all(s['complete'] for s in studies);paths=[p for s in studies for p in s.get('optimizer_call_paths',[])]
 assert len(paths)==len(set(paths))
 if complete:assert len(paths)==192,'Final audit requires exactly192 unique optimizer calls'
 elif not args.allow_incomplete:raise ValueError('Studies incomplete; pass --allow-incomplete for explicitly partial audit')
 output={'passed_for_observed_records':True,'complete':complete,'unique_optimizer_physics_calls':len(paths),'expected_final_optimizer_calls':192,
  'physics_rerun':False,'studies':studies,'limitations':['Read-only RNG/gait/scoring audit does not independently reproduce physics.','Warm observations are separate from optimizer calls; copied observations must be accounted once via reuse provenance.'],
  'unique_warm_physics_calls':sum(s.get('warm_physics',0) for s in studies),'reused_optimizer_calls_already_in_total':sum(r['kind']=='optimizer' for s in studies for r in s.get('reused_records_verified',[])),
  'auditor_sha256':sha(Path(__file__))}
 output['archived_path_portability_check_passed']=portability_passed
 dest=ROOT/'artifacts/cad_turn_v2/independent_optimizer_audit.json';dest.write_text(json.dumps(output,indent=2)+'\n',encoding='utf-8')
 print(json.dumps({'complete':complete,'passed_for_observed_records':True,'optimizer_calls':len(paths)}))

if __name__=='__main__':main()

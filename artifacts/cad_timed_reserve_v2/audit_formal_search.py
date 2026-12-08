"""Read-only deterministic audit of recorded timed searches; no physics replay."""
import sys,json,hashlib
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from scripts.optimize_timed_gaits import assess,make_gait,make_turn

def read(p):return json.loads(p.read_text(encoding='utf8'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def audit():
 results={};total=0
 for motion in ('forward','left','right'):
  folder=ROOT/'artifacts/cad_timed_reserve_v2/formal'/motion
  manifest=read(folder/'manifest.json');completed=read(folder/'complete.json') if (folder/'complete.json').exists() else None
  for name,digest in manifest['hashes'].items():
   assert sha(ROOT/name)==digest,('current',name)
   assert sha(folder/'sources'/name)==digest,('archive',name)
  profile=read(ROOT/'models/cad_mass_v5/profile.json')
  screens=[]
  for p in sorted((folder/'screens').glob('candidate_*.json')):
   r=read(p)
   if not r['invalid_ik']:screens.append(r)
  if not (folder/'warm.json').exists():
   results[motion]=dict(formal_physics=0,screen_physics=len(screens),complete=False);continue
  warm=read(folder/'warm.json');assert warm==max(screens,key=lambda r:r['score'])
  names=list(manifest['bounds']);low=np.array([manifest['bounds'][n][0]for n in names]);high=np.array([manifest['bounds'][n][1]for n in names]);span=high-low
  motion_count=0;invalid=0;run_reports={}
  for method in manifest['methods']:
   for seed in manifest['seeds']:
    run=folder/f'{method}_{seed}';cp=read(run/'checkpoint.json') if (run/'checkpoint.json').exists() else None
    if cp is None:run_reports[run.name]=dict(physics=0,invalid_ik=0);continue
    rng=np.random.default_rng(seed);best=warm;sigma=.035;history=[]
    for attempt in range(cp['attempts']):
     raw=rng.uniform(low,high) if method=='random' else rng.normal([best['parameters'][n]for n in names],span*sigma)
     params=dict(warm['parameters']);params.update(zip(names,map(float,np.clip(raw,low,high))))
     r=read(run/f'proposal_{attempt:04d}.json');assert params==r['parameters'],(motion,method,seed,attempt,'proposal')
     if r['invalid_ik']:
      try: make_gait(profile,params) if motion=='forward' else make_turn(profile,params,motion)
      except ValueError:pass
      else:raise AssertionError('False IK rejection')
      invalid+=1;continue
     expected=assess(r['metrics'],motion)
     for k in ('valid','score','gates','speed'):assert expected[k]==r[k],(motion,method,seed,attempt,k)
     regenerated=make_gait(profile,params) if motion=='forward' else make_turn(profile,params,motion)
     assert regenerated==r['gait'],('gait',motion,method,seed,attempt)
     metrics=r['metrics'];assert metrics['timed_command_hypothesis']=='previous_reference'
     assert metrics['duration_s']==25 and metrics['settle_s']==5 and metrics['target_control_interval_s']==.02
     improved=r['score']>best['score']
     if improved:best=r
     if method=='hill':sigma=float(np.clip(sigma*(1.15 if improved else .85),.008,.12))
     history.append(dict(evaluation=len(history)+1,proposal=attempt,source=r['source'],valid=r['valid'],speed=r['speed'],score=r['score'],accepted=improved,best_score=best['score'],best_qualified_speed=best['speed']if best['valid']else None,sigma=sigma))
    assert cp['history']==history and cp['best']==best and cp['rng_state']==rng.bit_generator.state
    assert len(history)<=manifest['budget_per_method_seed']
    motion_count+=len(history);run_reports[run.name]=dict(physics=len(history),invalid_ik=cp['attempts']-len(history),history_exact=True,rng_exact=True)
  if completed:
   assert completed['physics_evaluations']==motion_count==24
   assert completed['invalid_ik']==invalid
   assert completed['screen_physics']==len(screens)
  total+=motion_count;results[motion]=dict(formal_physics=motion_count,screen_physics=len(screens),invalid_ik=invalid,complete=bool(completed),runs=run_reports,source_hashes_verified=len(manifest['hashes']))
 result=dict(passed=True,complete=False,formal_physics_evaluations=total,formal_finished=all(r['complete']for r in results.values()),motions=results,note='Completed-prefix deterministic proposal/RNG/incumbent/gate/gait/source audit only. Final completion additionally requires selected holdout evidence. Warm screens excluded; frequency refinements and baselines excluded.')
 out=ROOT/'artifacts/cad_timed_reserve_v2/independent_formal_prefix_audit.json';out.write_text(json.dumps(result,indent=2)+'\n',encoding='utf8')
 print(json.dumps(result))
if __name__=='__main__':audit()

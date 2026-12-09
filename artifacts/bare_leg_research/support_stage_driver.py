"""Broadened foot-removed search around the existing supported gait; no hardware."""
import os
os.environ.setdefault('OMP_NUM_THREADS','1');os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import copy,hashlib,json,math,random,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
from scripts.bare_leg_sim import run_trial
from scripts.optimize_bare_leg import assess
from scripts.optimize_foot_catch import write
from me193.leg_coordinates import planar_fk,planar_ik,outward_sign
from me193.shared import validate_gait
OUT=ROOT/'artifacts/bare_leg_research/support_stage_v1'
BOUNDS=dict(frequency=(.06,.16),transfer=(-.015,.025),sway=(-.004,.008),stride=(.65,1.1))

def build(source,p):
 g=copy.deepcopy(source);g['id']='research-bare-support-transfer';g['name']='Research only - bare lower leg support transfer'
 means={leg:sum(planar_fk(f['positions'][leg+'_hip'],f['positions'][leg+'_knee'])[0] for f in g['trajectory']['frames'])/len(g['trajectory']['frames']) for leg in ('fl','fr','rl','rr')}
 for frame in g['trajectory']['frames']:
  phase=frame['phase'];transfer=p['transfer']*(1+math.cos(4*math.pi*(phase-.4)))/2
  sway=p['sway']*math.cos(2*math.pi*(phase-.025))
  for leg in means:
   x,down=planar_fk(frame['positions'][leg+'_hip'],frame['positions'][leg+'_knee'])
   x=means[leg]+p['stride']*(x-means[leg])+outward_sign(leg)*transfer
   down+=sway*(1 if leg in ('fl','rl') else -1)
   h,k=planar_ik(x,down)
   if not -2*math.pi/3<=h<=2*math.pi/3 or not 0<=k<=2*math.pi/3:raise ValueError('Electrical limits')
   frame['positions'][leg+'_hip']=h;frame['positions'][leg+'_knee']=k
 for n in g['joints']:
  vals=[f['positions'][n] for f in g['trajectory']['frames']];lo,hi=min(vals),max(vals)
  g['joints'][n]=dict(offset_rad=(lo+hi)/2,amplitude_rad=(hi-lo)/2,phase_rad=0.)
 g['frequency_hz']=p['frequency'];g['trajectory']['period_s']=1/p['frequency']
 g['metadata'].update(parameters=p,hardware_validated=False,target_slew_rad_s=5.,
  verification='Research only: common fore/aft support translation plus phase-dependent bilateral leg-depth variation. No servo zero trims. Bare CAD shank; nominal arm0 and unmeasured friction.')
 return validate_gait(g)

def main():
 if (OUT/'manifest.json').exists():raise ValueError('Preserve prior output')
 source=json.loads((ROOT/'gaits/forward120/supported-crawl.json').read_text());seed=1931211;rng=random.Random(seed)
 start=time.monotonic();history=[];best=None
 base=dict(frequency=source['frequency_hz']*.25,transfer=0.,sway=0.,stride=1.)
 incumbent=base.copy()
 write(OUT/'manifest.json',dict(seed=seed,bounds=BOUNDS,methods=['direct supported gait seed','seeded random search','hill climber'],source_gait='gaits/forward120/supported-crawl.json',nominal_bare_mu=.6,scale=1.,source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),runner_sha256=hashlib.sha256((ROOT/'scripts/bare_leg_sim.py').read_bytes()).hexdigest(),assumptions='Corrected shankcollision bothmodels. No fixed roundedcap. Arm0. Same reserve/tracking/roll gates as run_v2. Additional bilateraldepthphasevariation is a gait, not calibration trim.'))
 def evaluate(p,label,method):
  nonlocal best,incumbent
  folder=OUT/'search'/label
  try:
   gait=build(source,p);write(folder/'gait.json',gait)
   print('SEARCH',label,p,flush=True)
   m=run_trial(gait,foot_mode='bare',duration=3+2.005/gait['frequency_hz'],scale=1.,mu=.6,timestep=.001,record_dir=folder)
   r=dict(label=label,method=method,parameters=p,effective_frequency_hz=gait['frequency_hz'],metrics=m,**assess(m))
  except (ValueError,RuntimeError) as e:r=dict(label=label,method=method,parameters=p,qualified=False,score=-1e12,error=str(e))
  history.append(r);write(folder/'result.json',r)
  if 'metrics' in r and (best is None or r['score']>best['score']):best=r;incumbent=p.copy()
  write(OUT/'progress.json',dict(complete=False,best=best,history=history,elapsed_s=time.monotonic()-start))
  print('RESULT',label,r.get('qualified'),r.get('speed_cm_s'),r.get('checks'),r.get('error'),flush=True)
  return r
 evaluate(base,'seed_supported','seed')
 evaluate(dict(base,sway=.004),'seed_sway','seed')
 for i in range(8):
  method='random' if i%2==0 else 'hill'
  for retry in range(6):
   p={k:rng.uniform(*bounds) if method=='random' else max(bounds[0],min(bounds[1],rng.gauss(incumbent[k],.12*(bounds[1]-bounds[0])))) for k,bounds in BOUNDS.items()}
   r=evaluate(p,f'{method}_{i:02d}_{retry}',method)
   if 'metrics' in r:break
 comparisons=[];selected=None
 def compare(label,gait,mode,mu,video=False):
  folder=OUT/'comparison'/label;write(folder/'gait.json',gait);print('COMPARE',label,flush=True)
  try:
   m=run_trial(gait,foot_mode=mode,duration=3+4.005/gait['frequency_hz'],scale=1.,mu=mu,timestep=.0005,record_dir=folder,video=video)
   r=dict(label=label,foot_mode=mode,mu=mu,scale=1.,effective_frequency_hz=gait['frequency_hz'],cycle_period_s=1/gait['frequency_hz'],metrics=m,**assess(m))
  except (ValueError,RuntimeError) as e:r=dict(label=label,error=str(e),qualified=False)
  comparisons.append(r);write(OUT/'comparisons.json',comparisons);print('COMPARE_DONE',label,r.get('qualified'),r.get('speed_cm_s'),flush=True);return r
 for rank,entry in enumerate(sorted((r for r in history if 'metrics' in r),key=lambda r:r['score'],reverse=True)[:3]):
  gait=json.loads((OUT/'search'/entry['label']/'gait.json').read_text());label=f'optimized_bare_mu06_rank{rank+1}'
  result=compare(label,gait,'bare',.6,video=True)
  if result.get('qualified'):
   selected=dict(source_label=entry['label'],comparison_label=label,gait=gait,nominal_result=result);break
 if selected:
  gait=selected['gait'];write(OUT/'selected_gait.json',gait)
  compare('optimized_hinged_mu06',gait,'hinged',.6)
  low=compare('optimized_bare_mu035',gait,'bare',.35);high=compare('optimized_bare_mu08',gait,'bare',.8)
  selected['friction_holdouts_passed']=bool(low.get('qualified') and high.get('qualified'))
 write(OUT/'selection.json',selected if selected else dict(nominal_qualified=False,note='No final candidate passed fixed gates'))
 write(OUT/'complete.json',dict(complete=True,best_coarse=best,selected=selected,history=history,comparisons=comparisons,elapsed_s=time.monotonic()-start))
 print('COMPLETE',flush=True)
if __name__=='__main__':main()

"""Checkpointed non-rendering continuation of completed bare-foot searches."""
import os
os.environ.setdefault('OMP_NUM_THREADS','1');os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import concurrent.futures,copy,hashlib,json,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
from scripts.bare_leg_sim import run_trial
from scripts.optimize_bare_leg import assess
from scripts.optimize_foot_catch import write
OUT=ROOT/'artifacts/bare_leg_research/final_v1'

def evaluate(task):
 label,gait_path,mode,mu,scale=task;gait=json.loads((ROOT/gait_path).read_text());folder=OUT/'comparison'/label;write(folder/'gait.json',gait)
 m=run_trial(gait,foot_mode=mode,duration=3+4.005/(gait['frequency_hz']*scale),scale=scale,mu=mu,timestep=.0005,record_dir=folder,video=False)
 result=dict(label=label,foot_mode=mode,mu=mu,scale=scale,source_gait=gait_path,effective_frequency_hz=gait['frequency_hz']*scale,cycle_period_s=1/(gait['frequency_hz']*scale),metrics=m,**assess(m));write(folder/'result.json',result);return result

def main():
 if (OUT/'manifest.json').exists():raise ValueError('Existing continuation preserved')
 stage=json.loads((ROOT/'artifacts/bare_leg_research/support_stage_v1/progress.json').read_text())
 slow=json.loads((ROOT/'artifacts/bare_leg_research/run_v2/progress.json').read_text())
 fastpath='artifacts/bare_leg_research/support_stage_v1/search/'+stage['best']['label']+'/gait.json'
 slowpath='artifacts/bare_leg_research/run_v2/search/'+slow['best']['label']+'/gait.json'
 cadencepath='artifacts/bare_leg_research/support_cadence_v1/cadence90/gait.json'
 tasks=[('fast_bare_mu06',fastpath,'bare',.6,1.),('lowerlean_bare_mu06',cadencepath,'bare',.6,1.),
  ('supported_hinged_pads_mu18','gaits/forward120/supported-crawl.json','hinged',1.8,.25),
  ('fast_bare_mu035',fastpath,'bare',.35,1.),('fast_bare_mu08',fastpath,'bare',.8,1.),
  ('fast_hinged_mu06',fastpath,'hinged',.6,1.),('slow_bare_mu06',slowpath,'bare',.6,1.)]
 sources=[Path(__file__),ROOT/'scripts/bare_leg_sim.py',ROOT/'scripts/optimize_bare_leg.py']
 hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
 write(OUT/'manifest.json',dict(method='Continuation of finite seeded searches; no new optimizer iterations',tasks=tasks,hashes=hashes,
  previous_matched_pairs=['artifacts/bare_leg_research/run_v2/comparison/supported_hinged_mu06','artifacts/bare_leg_research/run_v2/comparison/supported_bare_mu06'],
  reason='Concurrent rendering jobs interrupted before metrics; only completed nonvideo results reused. All listed final comparisons rerun four cycles at0.5ms without rendering.',
  assumptions='Same frozen runner and nominal CADmass arm0; bareCADshanknotroundcap. Frictions unmeasured. Actualfeedback calibration not yet reflected in model.'))
 for p in sources:writepath=OUT/'sources'/'__'.join(p.relative_to(ROOT).parts);writepath.parent.mkdir(parents=True,exist_ok=True);writepath.write_bytes(p.read_bytes())
 started=time.monotonic();results=[]
 with concurrent.futures.ProcessPoolExecutor(max_workers=2) as pool:
  futures={pool.submit(evaluate,t):t[0] for t in tasks}
  for future in concurrent.futures.as_completed(futures):
   label=futures[future]
   try:r=future.result()
   except Exception as e:r=dict(label=label,qualified=False,error=str(e))
   results.append(r);write(OUT/'comparisons.json',results);print('DONE',label,r.get('qualified'),r.get('speed_cm_s'),r.get('error'),flush=True)
 by={r['label']:r for r in results};selected=next((by[n] for n in ['fast_bare_mu06','lowerlean_bare_mu06','slow_bare_mu06'] if by.get(n,{}).get('qualified')),None)
 if selected:
  original=json.loads((ROOT/selected['source_gait']).read_text());gait=copy.deepcopy(original)
  # Preserve frozen trial gait, but do not export inherited prior-foot validation as new evidence.
  gait['metadata']=dict(allow_turning=False,target_slew_rad_s=5.,hardware_validated=False,source_gait=selected['source_gait'],tested_speed_scale=selected['scale'],foot_geometry='Foot removed; retained CAD shank',
   qualification='Four-cycle nominal simulation only; not real-hardware validated',validation=selected,
   assumptions='Unmeasured friction .6; armslogical0; CADmass estimate. No fixed rounded cap or ball joint modeled.')
  write(OUT/'selected_gait.json',gait)
 write(OUT/'complete.json',dict(complete=True,comparisons=results,selected_label=selected['label'] if selected else None,
  fast_friction_holdouts_passed=bool(by.get('fast_bare_mu035',{}).get('qualified') and by.get('fast_bare_mu08',{}).get('qualified')),
  elapsed_s=time.monotonic()-started,previous_searches=['run_v2','support_stage_v1','support_cadence_v1'],
  caveat='Oldsearches incomplete only because video rendering was interrupted; all searchhistories retained. This continuation closes finalcomparisons.'))
 print('COMPLETE',flush=True)
if __name__=='__main__':main()

"""Explicit one-millisecond frequency probes near the tight-turn candidate."""
import os
for k in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[k]='1'
import hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_timed_gaits import assess,make_turn,write
from me193.sim.timed_runner import run_trial
from me193.sim.timed_reference import TimedReserveObserver
out=ROOT/'artifacts/cad_timed_reserve_v2/paired_refinement/right';source=ROOT/'artifacts/cad_timed_reserve_v2/frequency/right/proposal_01.json';base=json.loads(source.read_text());model=ROOT/'artifacts/cad_timed_reserve_v2/sensitivity_models/timestep_001/robot.xml';profile=json.loads(model.with_name('profile.json').read_text())
paths=[Path(__file__).resolve(),source,model,model.with_name('profile.json'),ROOT/'me193/sim/timed_runner.py',ROOT/'me193/sim/timed_reference.py',ROOT/'scripts/optimize_timed_gaits.py']
manifest=dict(scope='Targeted1msfrequencyprobes; must pass both nominal and1ms60s beforepreferredselection',frequencies=[.9,.925],duration_s=25,settle_s=5,reference_mode='previous_reference',control_interval_s=.02,initial_sole_clearance_m=.003,target_slew_rad_s=5,source_hashes={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()for p in paths})
if(out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest
write(out/'manifest.json',manifest);records=[]
for i,f in enumerate(manifest['frequencies']):
 p=out/f'proposal_{i:02d}.json';params=dict(base['parameters'],frequency_hz=f)
 if p.exists():r=json.loads(p.read_text());assert r['parameters']==params
 else:
  gait=make_turn(profile,params,'right');m=run_trial(gait,model,duration=25,settle=5,control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,reference_mode='previous_reference',observer=TimedReserveObserver(settle_s=5,control_interval_s=.02))
  r=dict(parameters=params,gait=gait,metrics=m,source=str(p.relative_to(ROOT)),invalid_ik=False,**assess(m,'right'));write(p,r)
 records.append(r);print(f,r['valid'],r['speed'],r['metrics']['stability']['max_com_excursion_m'],r['metrics']['stability']['motor_reserve']['peak_utilization'],flush=True)
write(out/'complete.json',dict(physics_evaluations=len(records),records=records,best=max(records,key=lambda r:r['score'])))

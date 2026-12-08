"""Separate lower-frequency rescue of a faster, infeasible random proposal."""
import os
for k in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[k]='1'
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_timed_gaits import assess,make_gait,write
from me193.sim.timed_runner import run_trial
from me193.sim.timed_reference import TimedReserveObserver

def main():
 p=argparse.ArgumentParser();p.add_argument('--formal',required=True);p.add_argument('--source',required=True);p.add_argument('--out',required=True);p.add_argument('--frequencies',type=float,nargs='+',default=[.5,.55]);a=p.parse_args()
 formal=Path(a.formal);source=Path(a.source);out=Path(a.out);warm=json.loads((formal/'complete.json').read_text())['best'];r=json.loads(source.read_text());model=ROOT/'models/cad_mass_v5/robot.xml';profile=json.loads(model.with_name('profile.json').read_text())
 paths=[Path(__file__).resolve(),formal/'manifest.json',formal/'complete.json',source,ROOT/'scripts/optimize_timed_gaits.py',ROOT/'me193/sim/timed_runner.py',ROOT/'me193/sim/timed_reference.py',model,model.with_name('profile.json')]
 hashes={str(x):hashlib.sha256(x.read_bytes()).hexdigest()for x in paths}
 manifest=dict(motion='forward',method='Prespecified downward frequency rescue',frequencies=a.frequencies,formal_manifest=str(formal/'manifest.json'),source=str(source),source_hashes=hashes,reference_mode='previous_reference',duration_s=25,settle_s=5,control_interval_s=.02,initial_sole_clearance_m=.003,target_slew_rad_s=5,warm_reused_excluded_from_budget=True)
 if(out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest
 write(out/'manifest.json',manifest);records=[]
 for i,f in enumerate(a.frequencies):
  params=dict(r['parameters'],frequency_hz=f);path=out/f'proposal_{i:02d}.json'
  if path.exists():rec=json.loads(path.read_text());assert rec['parameters']==params
  else:
   gait=make_gait(profile,params);m=run_trial(gait,model,duration=25,settle=5,control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,reference_mode='previous_reference',observer=TimedReserveObserver(settle_s=5,control_interval_s=.02))
   rec=dict(parameters=params,gait=gait,metrics=m,source=str(path),invalid_ik=False,**assess(m,'forward'));write(path,rec)
  records.append(rec);print(f,rec['valid'],rec['speed'],rec['gates'],flush=True)
 best=max([warm]+records,key=lambda r:r['score']);write(out/'complete.json',dict(physics_evaluations=len(records),best=best,records=records,warm_reused=True))
if __name__=='__main__':main()

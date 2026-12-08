"""Matched lift/frequency feasibility grid; separate from formal optimizer counts."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward import make_gait,assess
from me193.sim.runner import run_trial
from me193.sim.motor_reserve import ReserveObserver

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',required=True);p.add_argument('--out',required=True)
 p.add_argument('--frequencies',type=float,nargs='+',default=[.12,.16,.2]);p.add_argument('--lifts',type=float,nargs='+',default=[.03,.04,.05]);args=p.parse_args()
 source=ROOT/args.source;seed=json.loads(source.read_text())['parameters'];out=ROOT/args.out;out.mkdir(parents=True,exist_ok=True)
 profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text());sources=[source,Path(__file__),ROOT/'scripts/optimize_reserve_forward.py',ROOT/'me193/sim/motor_reserve.py',ROOT/'me193/sim/runner.py',ROOT/'me193/sim/stability.py',ROOT/'me193/sim/clearance.py',ROOT/'me193/sim/quadruped.py',ROOT/'models/cad_mass_v5/profile.json',ROOT/'models/cad_mass_v5/robot.xml']
 manifest=dict(kind='Targeted diagnostic grid, not formal optimizer calls',frequencies_hz=args.frequencies,lifts_m=args.lifts,source_hashes={s.relative_to(ROOT).as_posix():hashlib.sha256(s.read_bytes()).hexdigest() for s in sources})
 if (out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest
 (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
 for s in sources:
  dest=out/'sources'/s.relative_to(ROOT);dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(s.read_bytes())
 results=[]
 for lift in args.lifts:
  for frequency in args.frequencies:
   params=dict(seed,lift_m=lift,frequency_hz=frequency);folder=out/f'lift_{lift:.3f}_freq_{frequency:.3f}';folder.mkdir(exist_ok=True)
   try:gait=make_gait(profile,params)
   except ValueError as error:results.append(dict(parameters=params,invalid_ik=True,error=str(error)));continue
   if (folder/'metrics.json').exists():assert json.loads((folder/'gait.json').read_text())==gait;m=json.loads((folder/'metrics.json').read_text())
   else:m=run_trial(gait,ROOT/'models/cad_mass_v5/robot.xml',duration=5+max(8,4/frequency)+.02,settle=5,control_interval_s=.02,paddle_slew_rad_s=5.,initial_sole_clearance_m=.003,record_dir=folder,observer=ReserveObserver(settle_s=5,control_interval_s=.02))
   assessment=assess(m);assessment['gates']['body_tilt']=m['maximum_body_tilt_deg']<=10;assessment['valid']=all(assessment['gates'].values())
   row=dict(parameters=params,invalid_ik=False,metrics=m,assessment=assessment,trial=folder.relative_to(ROOT).as_posix());results.append(row)
   r=m['stability']['motor_reserve'];print(folder.name,'valid',assessment['valid'],'util',round(r['peak_utilization'],3),'lift',{k:v['cycle_fraction'] for k,v in m['foot_lift']['legs'].items()},flush=True)
   (out/'summary.json').write_text(json.dumps({'complete':False,'cases':results},indent=2)+'\n')
 (out/'summary.json').write_text(json.dumps({'complete':True,'cases':results},indent=2)+'\n')

if __name__=='__main__':main()

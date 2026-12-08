"""Explicit posture/loading diagnostics; no relaxed reserve gate or model changes."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward import make_gait,assess,DEFAULTS
from me193.cad.kinematics import fk,ik
from me193.sim.runner import run_trial
from me193.sim.motor_reserve import ReserveObserver

def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--mode',choices=['static','unload'],required=True);args=parser.parse_args()
 out=ROOT/'artifacts/cad_motor_reserve_v1/forward'/('diagnostic_'+args.mode);out.mkdir(exist_ok=True)
 profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text());sources=[Path(__file__),ROOT/'scripts/optimize_reserve_forward.py',ROOT/'me193/sim/motor_reserve.py',ROOT/'me193/sim/runner.py',ROOT/'me193/sim/stability.py',ROOT/'me193/sim/quadruped.py',ROOT/'me193/sim/clearance.py',ROOT/'me193/cad/kinematics.py',ROOT/'models/cad_mass_v5/profile.json',ROOT/'models/cad_mass_v5/robot.xml']
 manifest={'mode':args.mode,'source_hashes':{p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},'static_note':'Stationary support does not require gait-cycle lift; reserve/tracking gates unchanged. Moving cases require every forward/lift gate.'}
 if (out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest
 (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
 for p in sources:
  target=out/'sources'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(p.read_bytes())
 cases=[]
 if args.mode=='static':
  for front,rear,z in [(.14,-.16,-.21),(.19,-.20,-.215),(.21,-.21,-.22)]:cases.append(dict(DEFAULTS,front_x_m=front,rear_x_m=rear,stance_z_m=z,arm_angle=-.6))
 else:
  for front,rear,z in [(.19,-.20,-.215),(.21,-.21,-.22)]:
   for roll in (.06,.10):
    for order in (None,{'fl':0.,'rl':.25,'fr':.5,'rr':.75}):cases.append(dict(DEFAULTS,front_x_m=front,rear_x_m=rear,stance_z_m=z,arm_angle=-.6,frequency_hz=.2,stroke_m=.02,lift_m=.012,duty_factor=.8,weight_shift_x_m=.04,weight_shift_roll_rad=roll,phase_offsets=order))
 rows=[]
 for i,p in enumerate(cases):
  folder=out/f'case_{i:02d}';folder.mkdir(exist_ok=True)
  try:g=make_gait(profile,p)
  except ValueError as error:
   rows.append(dict(index=i,parameters=p,invalid_ik=True,error=str(error)));continue
  if args.mode=='static':
   positions={'arm_l':-.6,'arm_r':-.6}
   for leg in ('fl','fr','rl','rr'):
    point=fk(profile,leg);point[0]=p['front_x_m'] if leg.startswith('f') else p['rear_x_m'];point[2]=p['stance_z_m'];h,k=ik(profile,leg,point)
    positions[leg+'_hip']=float(h);positions[leg+'_knee']=float(k)
   for frame in g['trajectory']['frames']:frame['positions']=dict(positions)
   for joint in g['joints']:g['joints'][joint].update(offset_rad=positions[joint],amplitude_rad=0.)
  if (folder/'metrics.json').exists():assert json.loads((folder/'gait.json').read_text())==g;m=json.loads((folder/'metrics.json').read_text())
  else:m=run_trial(g,ROOT/'models/cad_mass_v5/robot.xml',duration=10 if args.mode=='static' else 25.02,settle=5,record_dir=folder,control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,observer=ReserveObserver(settle_s=5,control_interval_s=.02))
  reserve=m['stability']['motor_reserve'];row=dict(index=i,parameters=p,invalid_ik=False,motor_reserve=reserve,nominal_metrics=m,qualification='static motor-only' if args.mode=='static' else assess(m));rows.append(row)
  (out/'summary.json').write_text(json.dumps({'complete':False,'cases':rows},indent=2)+'\n')
  print(args.mode,i,'reserve',reserve['valid'],'util',round(reserve['peak_utilization'],3),'rms',round(reserve['rms_tracking_deg'],3),'peak',round(reserve['peak_tracking_deg'],3),'lift',m['foot_lift']['all_feet_lift'],flush=True)
 (out/'summary.json').write_text(json.dumps({'complete':True,'cases':rows},indent=2)+'\n')

if __name__=='__main__':main()

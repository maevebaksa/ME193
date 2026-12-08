"""Ten-call speed-only coordinate search from a verified reserve-qualified gait."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward_v2 import make_gait,assess
from me193.sim.runner import run_trial
from me193.sim.motor_reserve import ReserveObserver

def main():
 out=ROOT/'artifacts/cad_motor_reserve_v1/forward/speed_local_v1'
 if out.exists():raise ValueError('Preserve old study; choose fresh protocol/output')
 out.mkdir(parents=True);source=ROOT/'artifacts/cad_motor_reserve_v1/forward/formal_v2/hillclimb_19502/proposal_0009.json'
 best=json.loads(source.read_text());assert best['valid'];best['record_path']=source.relative_to(ROOT).as_posix()
 profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
 files=[source,Path(__file__),ROOT/'scripts/optimize_reserve_forward_v2.py']+[ROOT/'me193/sim'/n for n in ('motor_reserve.py','runner.py','stability.py','clearance.py','quadruped.py')]+[ROOT/'me193/cad/kinematics.py',ROOT/'me193/shared.py',ROOT/'me193/trajectory.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json']
 hashes={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
 def write(p,d):p.write_text(json.dumps(d,indent=2,allow_nan=False)+'\n',encoding='utf-8')
 manifest=dict(method='deterministic coordinate grid then local polling',budget=10,warm_source=source.relative_to(ROOT).as_posix(),frequency_grid_hz=[.35,.40,.45],stroke_grid_m=[.018,.020,.022],frequency_refinement_hz=.0125,stroke_refinement_m=.001,selection='Highest signed COM speed subject to all frozen v2 reserve/tracking/lift/stability/direction gates',fixed='All parameters except frequency_hz and stroke_m, including lift/duty/phase/geometry/arms',source_hashes=hashes)
 write(out/'manifest.json',manifest)
 for p in files:
  target=out/'sources'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(p.read_bytes())
 records=[];history=[]
 def poll(key,values,label):
  nonlocal best
  incumbent=best;results=[]
  for value in values:
   params=dict(incumbent['parameters']);params[key]=value
   try:gait=make_gait(profile,params)
   except ValueError as error:
    records.append(dict(parameters=params,invalid_ik=True,error=str(error),stage=label));continue
   m=run_trial(gait,ROOT/'models/cad_mass_v5/robot.xml',duration=5+4/params['frequency_hz']+.02,settle=5,control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,observer=ReserveObserver())
   r=dict(parameters=params,gait=gait,metrics=m,invalid_ik=False,stage=label,**assess(m));path=out/f'proposal_{len(records)+1:02d}.json';r['record_path']=path.relative_to(ROOT).as_posix();write(path,r);records.append(r);results.append(r)
   if r['valid'] and r['metrics']['speed_m_s']>best['metrics']['speed_m_s']:best=r
   history.append(dict(proposal=len(records),stage=label,valid=r['valid'],speed_cm_s=m['speed_m_s']*100,peak_utilization=m['stability']['motor_reserve']['peak_utilization'],best_speed_cm_s=best['metrics']['speed_m_s']*100,best_record=best['record_path']))
   write(out/'progress.json',dict(complete=False,physics_calls=sum(not r['invalid_ik'] for r in records),best=best,history=history))
   print(label,key,value,'valid',r['valid'],'cm/s',round(m['speed_m_s']*100,4),'util',round(m['stability']['motor_reserve']['peak_utilization'],4),'best',round(best['metrics']['speed_m_s']*100,4),flush=True)
 poll('frequency_hz',manifest['frequency_grid_hz'],'frequency_grid')
 poll('stroke_m',manifest['stroke_grid_m'],'stroke_grid')
 f=best['parameters']['frequency_hz'];poll('frequency_hz',[f-.0125,f+.0125],'frequency_refinement')
 s=best['parameters']['stroke_m'];poll('stroke_m',[s-.001,s+.001],'stroke_refinement')
 assert hashes=={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
 write(out/'complete.json',dict(complete=True,physics_calls=sum(not r['invalid_ik'] for r in records),invalid_ik=sum(r['invalid_ik'] for r in records),best=best,history=history))

if __name__=='__main__':main()

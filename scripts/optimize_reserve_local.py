"""Deterministic coordinate pattern search around the all-lifting posture.

This is a separate local method, not counted as random/hill comparison trials.
Both signs of each coordinate are evaluated from the incumbent. A complete
poll selects the best feasible-speed/feasibility score; failed sweeps shrink
the mesh. Original frozen physics and hard acceptance gates are unchanged.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward_v2 import make_gait,assess
from me193.sim.motor_reserve import ReserveObserver
from me193.sim.runner import run_trial

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--budget',type=int,default=20)
    p.add_argument('--out',default='artifacts/cad_motor_reserve_v1/local_pattern');a=p.parse_args()
    out=ROOT/a.out
    if out.exists():raise ValueError('Use fresh output for reproducible search')
    out.mkdir(parents=True)
    source=ROOT/'artifacts/cad_motor_reserve_v1/support_refine_probe/probe.json'
    best=json.loads(source.read_text());best.update(assess(best['metrics']))
    profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
    coordinates=[('frequency_hz',.025,.10,.4),('front_x_m',.005,.18,.23),('rear_x_m',.005,-.18,-.12),
                 ('stance_z_m',.005,-.23,-.20),('weight_shift_x_m',.01,.01,.06),
                 ('weight_shift_roll_rad',.02,.02,.12),('duty_factor',.025,.76,.9),
                 ('lift_m',.005,.02,.05),('stroke_m',.005,.01,.06)]
    sources=[source,Path(__file__),ROOT/'scripts/optimize_reserve_forward_v2.py',ROOT/'me193/sim/motor_reserve.py',ROOT/'me193/sim/runner.py',ROOT/'me193/sim/quadruped.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json']
    hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (out/'manifest.json').write_text(json.dumps(dict(method='coordinate_pattern_search',coordinates=coordinates,budget=a.budget,warm_source=source.relative_to(ROOT).as_posix(),source_sha256=hashes,settle_s=5,duration_s=32,control_interval_s=.02),indent=2)+'\n')
    count=0;attempt=0;mesh=1.;history=[]
    while count<a.budget:
        sweep_improved=False
        for name,step,lo,hi in coordinates:
            incumbent=best;poll=[]
            for sign in (-1,1):
                if count>=a.budget:break
                params=dict(incumbent['parameters']);params[name]=max(lo,min(hi,params[name]+sign*mesh*step))
                if params==incumbent['parameters']:continue
                attempt+=1
                try:gait=make_gait(profile,params)
                except ValueError as error:
                    (out/f'rejected_{attempt:04d}.json').write_text(json.dumps(dict(parameters=params,error=str(error),invalid_ik=True),indent=2)+'\n');continue
                metrics=run_trial(gait,ROOT/'models/cad_mass_v5/robot.xml',duration=32,settle=5,
                    control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,observer=ReserveObserver())
                count+=1;record=dict(parameters=params,gait=gait,metrics=metrics,invalid_ik=False,**assess(metrics),coordinate=name,sign=sign,mesh=mesh)
                path=out/f'proposal_{count:04d}.json';path.write_text(json.dumps(record,indent=2,allow_nan=False)+'\n')
                record['record_path']=path.relative_to(ROOT).as_posix();poll.append(record)
                print(count,name,sign,'valid',record['valid'],'score',record['score'],'util',metrics['stability']['motor_reserve']['peak_utilization'],flush=True)
            if poll:
                candidate=max(poll,key=lambda r:r['score'])
                if candidate['score']>best['score']:best=candidate;sweep_improved=True
            history.append(dict(completed_physics=count,coordinate=name,mesh=mesh,best_score=best['score'],best_valid=best['valid'],best_record=best.get('record_path',str(source.relative_to(ROOT)))))
            (out/'checkpoint.json').write_text(json.dumps(dict(complete=False,completed_physics=count,attempts=attempt,best=best,history=history),indent=2,allow_nan=False)+'\n')
            if count>=a.budget:break
        if not sweep_improved:mesh*=.5
        if mesh<.0625:break
    if hashes!={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}:raise ValueError('Study sources changed')
    (out/'complete.json').write_text(json.dumps(dict(complete=True,completed_physics=count,attempts=attempt,best=best,history=history),indent=2,allow_nan=False)+'\n')

if __name__=='__main__':main()

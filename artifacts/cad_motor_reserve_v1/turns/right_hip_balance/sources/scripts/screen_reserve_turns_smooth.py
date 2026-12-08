"""Run an explicit, archived list of reserve-constrained turning hypotheses."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse,hashlib,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.turning_reserve import make_turn
from me193.sim.runner import run_trial
from me193.sim.motor_reserve import ReserveObserver,LIMITS
from scripts.optimize_reserve_turns import write
from scripts.optimize_reserve_turns_v3 import shaped_assess as assess

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--candidates',required=True);parser.add_argument('--model-dir',required=True)
    parser.add_argument('--direction',choices=['left','right'],required=True);parser.add_argument('--out',required=True)
    parser.add_argument('--duration',type=float,default=25);parser.add_argument('--settle',type=float,default=5)
    args=parser.parse_args();root=Path(__file__).resolve().parents[1];out=Path(args.out)
    model_dir=Path(args.model_dir).resolve();candidate_path=Path(args.candidates).resolve()
    if not model_dir.is_relative_to(root)or not candidate_path.is_relative_to(root):raise ValueError('Study inputs must be inside repository')
    model=model_dir/'robot.xml';profile=json.loads((model_dir/'profile.json').read_text());candidates=json.loads(candidate_path.read_text())
    sources=[Path(__file__).resolve(),root/'scripts/optimize_reserve_turns.py',root/'scripts/optimize_turning_v2.py',root/'scripts/optimize_reserve_turns_v3.py',root/'me193/sim/turning_v2.py',root/'me193/sim/turning_reserve.py',root/'me193/sim/quadruped.py',
        root/'me193/sim/runner.py',root/'me193/sim/motor_reserve.py',root/'me193/sim/stability.py',root/'me193/sim/clearance.py',
        root/'me193/cad/kinematics.py',root/'me193/shared.py',root/'me193/trajectory.py',model,model_dir/'profile.json',candidate_path]+sorted((model_dir/'meshes').glob('*.stl'))
    manifest=dict(direction=args.direction,model_id=profile['model_id'],duration_s=args.duration,settle_s=args.settle,limits=LIMITS,
        max_excursion_m=.06,control_interval_s=.02,target_slew_rad_s=5,initial_sole_clearance_m=.003,
        hashes={p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()for p in sources})
    if(out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest
    write(out/'manifest.json',manifest)
    for p in sources:
        target=out/'sources'/p.relative_to(root);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(p.read_bytes())
    records=[]
    for i,parameters in enumerate(candidates):
        path=out/f'candidate_{i:02d}.json'
        if path.exists():
            r=json.loads(path.read_text());assert r['parameters']==parameters
        else:
            try:gait=make_turn(profile,parameters,args.direction)
            except ValueError as error:
                r=dict(parameters=parameters,invalid_ik=True,error=str(error));write(path,r);records.append(r);continue
            folder=out/'trials'/f'candidate_{i:02d}'
            m=run_trial(gait,model,duration=args.duration,settle=args.settle,control_interval_s=.02,paddle_slew_rad_s=5,
                initial_sole_clearance_m=.003,record_dir=folder,observer=ReserveObserver(settle_s=args.settle,control_interval_s=.02,record_path=folder/'stability.csv'))
            r=dict(parameters=parameters,gait=gait,metrics=m,invalid_ik=False,**assess(m,args.direction,.06));write(path,r)
        records.append(r);measured=[x for x in records if not x['invalid_ik']]
        write(out/'summary.json',dict(complete=False,physics_evaluations=len(measured),invalid_ik=len(records)-len(measured),
            qualified_count=sum(x['valid']for x in measured),best=max(measured,key=lambda x:x['score'])if measured else None))
        if not r['invalid_ik']:print(i,r['valid'],r['reserve']['peak_utilization'],r['reserve']['peak_tracking_deg'],r['score'],flush=True)
    measured=[x for x in records if not x['invalid_ik']]
    write(out/'summary.json',dict(complete=True,physics_evaluations=len(measured),invalid_ik=len(records)-len(measured),qualified_count=sum(x['valid']for x in measured),best=max(measured,key=lambda x:x['score'])if measured else None))

if __name__=='__main__':main()

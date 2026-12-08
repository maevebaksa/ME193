"""Local random/CEM/hill optimization of the all-lifting smooth turn family."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse,hashlib,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts import optimize_reserve_turns as engine
from scripts.optimize_reserve_turns_v3 import shaped_assess
from me193.sim.turning_reserve import make_turn
from me193.sim.runner import run_trial
from me193.sim.motor_reserve import ReserveObserver,LIMITS

BOUNDS=dict(frequency_hz=(.30,.36),stroke_m=(.013,.018),front_x_m=(.176,.181),inner_ratio=(-.4,0.0))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-dir',required=True);parser.add_argument('--direction',choices=['left','right'],required=True)
    parser.add_argument('--warm',required=True);parser.add_argument('--out',required=True)
    parser.add_argument('--seeds',nargs='+',type=int,default=[19611]);parser.add_argument('--budget',type=int,default=4)
    args=parser.parse_args();root=Path(__file__).resolve().parents[1];out=Path(args.out);model_dir=Path(args.model_dir).resolve();warm_path=Path(args.warm).resolve()
    if not model_dir.is_relative_to(root)or not warm_path.is_relative_to(root):raise ValueError('Inputs must be within repository')
    model=model_dir/'robot.xml';profile=json.loads((model_dir/'profile.json').read_text());warm=json.loads(warm_path.read_text())
    if warm['gait']['model_id']!=profile['model_id']or warm['gait']['metadata']['requested_turn']!=args.direction:raise ValueError('Warm identity mismatch')
    if warm['metrics']['duration_s']!=25 or warm['metrics']['settle_s']!=5 or warm['metrics']['target_control_interval_s']!=.02:raise ValueError('Warm protocol mismatch')
    warm.update(shaped_assess(warm['metrics'],args.direction,.06))
    sources=[Path(__file__).resolve(),root/'scripts/optimize_reserve_turns.py',root/'scripts/optimize_reserve_turns_v3.py',root/'scripts/optimize_turning_v2.py',
        root/'me193/sim/turning_reserve.py',root/'me193/sim/turning_v2.py',root/'me193/sim/quadruped.py',root/'me193/sim/runner.py',root/'me193/sim/motor_reserve.py',
        root/'me193/sim/stability.py',root/'me193/sim/clearance.py',root/'me193/cad/kinematics.py',root/'me193/shared.py',root/'me193/trajectory.py',
        model,model_dir/'profile.json',warm_path]+sorted((model_dir/'meshes').glob('*.stl'))
    manifest=dict(direction=args.direction,model_id=profile['model_id'],methods=['cem','hill','random'],seeds=args.seeds,budget_per_method_seed=args.budget,
        bounds=BOUNDS,duration_s=25,settle_s=5,control_interval_s=.02,target_slew_rad_s=5,initial_sole_clearance_m=.003,limits=LIMITS,max_excursion_m=.06,
        warm_source=warm_path.relative_to(root).as_posix(),shared_warm_excluded_from_budget=True,
        hashes={p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()for p in sources})
    manifest=json.loads(json.dumps(manifest))
    if(out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest
    engine.write(out/'manifest.json',manifest);engine.write(out/'warm.json',warm)
    for p in sources:
        target=out/'sources'/p.relative_to(root);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(p.read_bytes())
    def evaluate(parameters,path,metadata):
        if path.exists():
            r=json.loads(path.read_text());assert r['parameters']==parameters;return r
        try:gait=make_turn(profile,parameters,args.direction)
        except ValueError as error:
            r=dict(parameters=parameters,invalid_ik=True,error=str(error),**metadata);engine.write(path,r);return r
        metrics=run_trial(gait,model,duration=25,settle=5,control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,
            observer=ReserveObserver(settle_s=5,control_interval_s=.02))
        r=dict(parameters=parameters,gait=gait,metrics=metrics,invalid_ik=False,**shaped_assess(metrics,args.direction,.06),**metadata)
        engine.write(path,r)
        if r['valid']:engine.write(out/'latest_qualified.json',r)
        return r
    engine.BOUNDS=BOUNDS;results={}
    for method in ('cem','hill','random'):
        for seed in args.seeds:
            results[f'{method}_{seed}']=engine.optimize(evaluate,warm,method,seed,args.budget,out/f'{method}_{seed}')
            engine.write(out/'progress.json',dict(completed_runs=list(results),best=max([warm]+[r['best']for r in results.values()],key=lambda r:r['score'])))
    best=max([warm]+[r['best']for r in results.values()],key=lambda r:r['score'])
    engine.write(out/'complete.json',dict(physics_evaluations=sum(len(r['history'])for r in results.values()),invalid_ik=sum(r['invalid_ik']for r in results.values()),best=best,qualified=best['valid'],runs=results))

if __name__=='__main__':main()

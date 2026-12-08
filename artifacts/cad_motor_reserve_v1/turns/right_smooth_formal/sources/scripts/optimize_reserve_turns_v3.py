"""Formal reserve-constrained turning with continuous infeasible lift shaping.

This version expands only search parameter bounds. It reuses the archived
optimizer engine and unchanged physics/observer gates, including infeasible
warm starts when no screen candidate has qualified.
"""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse,hashlib,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts import optimize_reserve_turns as engine
from me193.sim.turning_v2 import make_turn
from me193.sim.runner import run_trial
from me193.sim.motor_reserve import ReserveObserver,LIMITS

SEARCH_BOUNDS=dict(engine.BOUNDS,frequency_hz=(.15,.6),lift_m=(.012,.045),duty_factor=(.65,.9),
    front_x_m=(.12,.22),rear_x_m=(-.20,-.10),stance_z_m=(-.23,-.19),
    weight_shift_x_m=(0,.05),weight_shift_roll_rad=(0,.11),weight_shift_lead_cycles=(-.02,.15))

def shaped_assess(metrics,direction,max_excursion):
    result=engine.assess(metrics,direction,max_excursion)
    feet=metrics['foot_lift']['legs'];contacts=metrics['foot_contact']
    clearance=.5*sum(min(2.,max(0.,(.002-v['maximum_clearance_m'])/.002))for v in feet.values())/len(feet)
    unloaded=.5*sum(max(0.,.05-v['unloaded_motion_steps']/max(1,v['motion_steps']))/.05 for v in contacts.values())/len(contacts)
    result['violation_terms']['continuous_clearance']=clearance
    result['violation_terms']['continuous_unloading']=unloaded
    if not result['valid']:result['score']=-1-sum(result['violation_terms'].values())
    return result

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-dir',required=True);parser.add_argument('--direction',choices=['left','right'],required=True)
    parser.add_argument('--out',required=True);parser.add_argument('--warm-dirs',nargs='+',required=True)
    parser.add_argument('--seeds',nargs='+',type=int,default=[19431,19432]);parser.add_argument('--budget',type=int,default=8)
    parser.add_argument('--duration',type=float,default=25.);parser.add_argument('--settle',type=float,default=5.)
    args=parser.parse_args();root=Path(__file__).resolve().parents[1];out=Path(args.out)
    model_dir=Path(args.model_dir).resolve()
    if not model_dir.is_relative_to(root):raise ValueError('Model inputs must be inside repository')
    if args.duration<=args.settle or args.budget<=0 or args.budget%4:raise ValueError('Invalid evaluation protocol')
    profile=json.loads((model_dir/'profile.json').read_text());model=model_dir/'robot.xml'
    warm_paths=sorted({p.resolve()for folder in args.warm_dirs for p in Path(folder).glob('*.json')if p.name.startswith(('candidate_','proposal_'))})
    if not warm_paths:raise ValueError('No archived warm observations')
    records=[]
    for path in warm_paths:
        if not path.is_relative_to(root):raise ValueError('Warm observations must be inside repository')
        r=json.loads(path.read_text())
        if 'invalid_ik'not in r:continue
        if r['invalid_ik']:continue
        if r['gait']['model_id']!=profile['model_id']or r['gait']['metadata']['requested_turn']!=args.direction:raise ValueError('Warm observation model/direction mismatch')
        m=r['metrics']
        if m['duration_s']!=args.duration or m['settle_s']!=args.settle or m['target_control_interval_s']!=.02 or m['stability']['motor_reserve']['limits']!=LIMITS:raise ValueError('Warm protocol differs')
        manifest_path=path.parent/'manifest.json'
        if not manifest_path.exists():manifest_path=path.parent.parent/'manifest.json'
        old_hashes={k.replace('\\','/'):v for k,v in json.loads(manifest_path.read_text())['hashes'].items()}
        for input_path in (model,root/'me193/sim/motor_reserve.py',root/'me193/sim/runner.py'):
            key=input_path.relative_to(root).as_posix()
            if old_hashes.get(key)!=hashlib.sha256(input_path.read_bytes()).hexdigest():raise ValueError('Warm physics/observer input changed: '+key)
        r.update(shaped_assess(r['metrics'],args.direction,.06));records.append(r)
    selected=max(records,key=lambda r:r['score'])
    sources=[Path(__file__).resolve(),root/'scripts/optimize_reserve_turns.py',root/'scripts/optimize_turning_v2.py',root/'me193/sim/turning_v2.py',
        root/'me193/sim/runner.py',root/'me193/sim/motor_reserve.py',root/'me193/sim/stability.py',root/'me193/sim/clearance.py',
        root/'me193/cad/kinematics.py',root/'me193/shared.py',root/'me193/trajectory.py',model,model_dir/'profile.json']
    manifest=dict(direction=args.direction,model_id=profile['model_id'],duration_s=args.duration,settle_s=args.settle,
        methods=['random','cem','hill'],seeds=args.seeds,physics_per_method_seed=args.budget,bounds=SEARCH_BOUNDS,
        gates=LIMITS,max_excursion_m=.06,target_slew_rad_s=5,control_interval_s=.02,initial_sole_clearance_m=.003,
        warm_physics_observations=len(records),warm_ik_rejections=len(warm_paths)-len(records),
        warm_sources={p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()for p in warm_paths},
        hashes={p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()for p in sources},
        selection='Common highest rescored feasibility observation. For invalid results only, add0.5mean clipped clearance deficit plus0.5mean unloaded-fraction deficit to5percent. All original hard lift/reserve/locomotion gates unchanged.')
    manifest=json.loads(json.dumps(manifest))
    if(out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest
    engine.write(out/'manifest.json',manifest);engine.write(out/'selected_warm.json',selected)
    for p in sources+warm_paths:
        target=out/'sources'/p.relative_to(root);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(p.read_bytes())
    def evaluate(parameters,path,metadata):
        if path.exists():
            record=json.loads(path.read_text());assert record['parameters']==parameters;return record
        try:gait=make_turn(profile,parameters,args.direction)
        except ValueError as error:
            record=dict(parameters=parameters,invalid_ik=True,error=str(error),**metadata);engine.write(path,record);return record
        metrics=run_trial(gait,model,duration=args.duration,settle=args.settle,control_interval_s=.02,paddle_slew_rad_s=5,
            initial_sole_clearance_m=.003,observer=ReserveObserver(settle_s=args.settle,control_interval_s=.02))
        record=dict(parameters=parameters,gait=gait,metrics=metrics,invalid_ik=False,**shaped_assess(metrics,args.direction,.06),**metadata)
        engine.write(path,record);return record
    # The reused engine exposes its proposal domain as configuration. This
    # assignment changes no gait, observer, motor or contact implementation.
    engine.BOUNDS=SEARCH_BOUNDS;results={}
    for method in ('random','cem','hill'):
        for seed in args.seeds:
            results[f'{method}_{seed}']=engine.optimize(evaluate,selected,method,seed,args.budget,out/f'{method}_{seed}')
            engine.write(out/'progress.json',dict(completed_runs=list(results),best=max([selected]+[r['best']for r in results.values()],key=lambda r:r['score'])))
    best=max([selected]+[r['best']for r in results.values()],key=lambda r:r['score'])
    engine.write(out/'complete.json',dict(physics_evaluations=sum(len(r['history'])for r in results.values()),
        warm_physics=len(records),invalid_ik=sum(r['invalid_ik']for r in results.values()),best=best,qualified=best['valid'],runs=results))

if __name__=='__main__':main()

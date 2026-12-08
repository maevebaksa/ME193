"""Replay fixed turn commands under declared model and force-pulse assumptions."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.runner import run_trial
from me193.sim.stability import StabilityObserver
from scripts.optimize_turning_v2 import assess

ROOT=Path(__file__).resolve().parents[1]
VARIANTS=ROOT/'artifacts/cad_turn_v2/variants'

def write(path,value):path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--gait',required=True)
    p.add_argument('--direction',choices=['left','right'],required=True);p.add_argument('--out',required=True)
    p.add_argument('--duration',type=float,default=30);p.add_argument('--cases',nargs='+',default=['all'])
    p.add_argument('--variants-dir',default='artifacts/cad_turn_v2/variants')
    p.add_argument('--pulses',action='store_true');p.add_argument('--pulse-start',type=float,default=12.)
    p.add_argument('--pulse-force',type=float,default=2.);p.add_argument('--max-excursion',type=float,default=.15)
    args=p.parse_args();source=ROOT/args.gait;original=json.loads(source.read_text());out=ROOT/args.out;out.mkdir(parents=True,exist_ok=True)
    variants=ROOT/args.variants_dir
    definitions=json.loads((variants/'summary.json').read_text())['cases']
    known={c['name'] for c in definitions}|{'nominal'}
    if args.cases!=['all'] and set(args.cases)-known:raise ValueError('Unknown sensitivity case')
    names=['nominal']+[c['name'] for c in definitions] if args.cases==['all'] else args.cases
    cases=[dict(name=name,model=(ROOT/'models/cad_mass_v5' if name=='nominal' else variants/name),pulses=None) for name in names]
    if args.pulses:
        if args.pulse_force<=0:raise ValueError('Pulse force must be positive')
        for axis in ('x','y'):
            for sign in (-1,1):
                force=[0.,0.,0.];force[0 if axis=='x' else 1]=sign*args.pulse_force
                # Applied wrench equals a horizontal push8cm above the base COM.
                torque=[-.08*force[1],.08*force[0],0.]
                cases.append(dict(name=f'push_{axis}_{sign:+d}',model=ROOT/'models/cad_mass_v5',pulses=[
                    dict(start_s=args.pulse_start,duration_s=.2,force_N=force,torque_Nm=torque)]))
    manifest=dict(gait_source=args.gait,gait_sha256=sha(source),direction=args.direction,duration_s=args.duration,
        settle_s=5,control_interval_s=.02,max_excursion_m=args.max_excursion,
        cases=[dict(name=c['name'],model=c['model'].relative_to(ROOT).as_posix(),model_sha256=sha(c['model']/'robot.xml'),pulses=c['pulses']) for c in cases],
        sources={name:sha(ROOT/name) for name in ('scripts/check_turn_robustness.py','me193/sim/runner.py','me193/sim/stability.py','scripts/optimize_turning_v2.py')},
        limitations='Declared engineering scenarios, not measured tolerances or probability estimates. No re-optimization between cases.')
    if (out/'manifest.json').exists() and json.loads((out/'manifest.json').read_text())!=manifest:raise ValueError('Preserve differing robustness study')
    write(out/'manifest.json',manifest);results=[]
    for name in manifest['sources']:
        archived=out/'sources'/name;archived.parent.mkdir(parents=True,exist_ok=True)
        archived.write_bytes((ROOT/name).read_bytes())
    for case in cases:
        folder=out/case['name'];folder.mkdir(exist_ok=True)
        profile=json.loads((case['model']/'profile.json').read_text());gait=copy.deepcopy(original);gait['model_id']=profile['model_id']
        if (folder/'metrics.json').exists():
            assert json.loads((folder/'gait.json').read_text())==gait
            metrics=json.loads((folder/'metrics.json').read_text())
        else:
            metrics=run_trial(gait,case['model']/'robot.xml',duration=args.duration,settle=5,record_dir=folder,
                control_interval_s=.02,observer=StabilityObserver(settle_s=5,record_path=folder/'support.csv'),
                force_pulses=case['pulses'],initial_sole_clearance_m=.003,paddle_slew_rad_s=5.)
        row=dict(case=case['name'],trial=folder.relative_to(ROOT).as_posix(),mass_kg=metrics['stability']['robot_mass_kg'],
            body_tilt_deg=metrics['maximum_body_tilt_deg'],joint_margin_rad=metrics['minimum_joint_limit_margin_rad'],
            nonfoot_ground_contact_steps=metrics['stability']['nonfoot_ground_contact_steps'],**assess(metrics,args.direction,args.max_excursion))
        row['gates']['no_nonfoot_ground_contact']=row['nonfoot_ground_contact_steps']==0
        row['valid']=all(row['gates'].values());results.append(row)
        write(out/'summary.json',dict(complete=False,cases=results))
        print(case['name'],'rate',round(row['signed_yaw_rate_deg_s'],3),'excursion',round(row['max_com_excursion_m'],3),'valid',row['valid'],flush=True)
    write(out/'summary.json',dict(complete=True,all_cases_pass=all(r['valid'] for r in results),cases=results))

if __name__=='__main__':main()

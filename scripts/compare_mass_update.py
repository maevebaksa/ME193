"""Replay unchanged earlier commands on the revised mass model at controller rate."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.runner import run_trial
from me193.sim.stability import StabilityObserver

ROOT=Path(__file__).resolve().parents[1]
CASES={
 'left':'artifacts/cad_turn_optimization/validation/left/seed19382_60s/gait.json',
 'right_fast':'artifacts/cad_turn_optimization/validation/right/seed19381_60s/gait.json',
 'right_tight':'artifacts/cad_turn_optimization/validation/right/seed19382_60s/gait.json',
 'forward_fast':'gaits/cad-clearance/four-leg-speed.json',
 'forward_straight':'gaits/cad-clearance/four-leg-fast.json'}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',choices=CASES,required=True)
    p.add_argument('--duration',type=float,default=60);args=p.parse_args()
    source=ROOT/CASES[args.case];gait=json.loads(source.read_text())
    original_id=gait['model_id'];gait['model_id']='me193-cad-mass-v5'
    out=ROOT/'artifacts/cad_turn_v2/baselines'/f'{args.case}_{args.duration:g}s'
    if out.exists() and (out/'metrics.json').exists():raise ValueError('Completed comparison exists; preserve its evidence')
    out.mkdir(parents=True,exist_ok=True)
    manifest=dict(source=CASES[args.case],source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        original_model_id=original_id,new_model_id=gait['model_id'],
        change='Model identity only in gait; all joint commands and arm positions unchanged. Revised mass/inertias, same geometry/limits/actuators.',
        control_interval_s=.02,duration_s=args.duration,settle_s=5,initial_sole_clearance_m=.003,
        runner_sha256=hashlib.sha256((ROOT/'me193/sim/runner.py').read_bytes()).hexdigest(),
        observer_sha256=hashlib.sha256((ROOT/'me193/sim/stability.py').read_bytes()).hexdigest())
    (out/'comparison.json').write_text(json.dumps(manifest,indent=2)+'\n')
    metrics=run_trial(gait,ROOT/'models/cad_mass_v5/robot.xml',duration=args.duration,settle=5,record_dir=out,
        observer=StabilityObserver(settle_s=5,record_path=out/'support.csv'),control_interval_s=.02,
        paddle_slew_rad_s=5,initial_sole_clearance_m=.003)
    print(json.dumps(dict(case=args.case,yaw_rate_deg_s=metrics['unwrapped_heading_change_deg']/metrics['measured_interval_s'],
        speed_cm_s=metrics['speed_cm_s'],max_excursion_m=metrics['stability']['max_com_excursion_m'],
        tilt_deg=metrics['maximum_body_tilt_deg'],margin_rad=metrics['minimum_joint_limit_margin_rad'],
        all_feet_lift=metrics['foot_lift']['all_feet_lift'],fallen=metrics['fallen'])))

if __name__=='__main__':main()

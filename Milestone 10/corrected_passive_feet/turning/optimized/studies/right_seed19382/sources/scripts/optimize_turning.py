"""Seeded random search followed by adaptive hill climbing for CAD walking turns.

Research trajectories are baked as forward samples, NOT deployable turn commands.
They must not enter the controller library without command-specific dispatch.
"""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.cad.kinematics import fk,ik
from me193.shared import validate_gait
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial

ROOT=Path(__file__).resolve().parents[1]
BOUNDS={'frequency_hz':(.25,.95),'stroke_m':(.035,.12),'lift_m':(.025,.065),
        'duty_factor':(.76,.90),'inner_ratio':(-1.,.8),'rear_stroke_scale':(.7,1.25),
        'weight_shift_x_m':(0.,.04),'weight_shift_roll_rad':(0.,.06),
        'stance_z_m':(-.215,-.185),'arm_angle':(-.6,0.)}
BASE=dict(frequency_hz=.4,stroke_m=.06,lift_m=.04,duty_factor=.8,inner_ratio=.5,
          rear_stroke_scale=1.,weight_shift_x_m=.02,weight_shift_roll_rad=.01,
          stance_z_m=-.2,arm_angle=0.)

def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def make_turn(profile,params,direction):
    p=copy.deepcopy(params);ratio=p.pop('inner_ratio');arm=p.pop('arm_angle')
    p.update(front_x_m=.17,rear_x_m=-.2,pattern='crawl',stance_profile='linear',
             phase_offsets={'fl':0.,'rl':.25,'fr':.5,'rr':.75},
             weight_shift_lead_cycles=.04,arm_pose={'arm_l':arm,'arm_r':arm})
    # Scale/reverse inside fore-aft sweep while preserving recovery/lift timing.
    # Unlike reversing time, the inside feet still swing in the same crawl order.
    gait=make_quadruped_gait(profile,**p)
    inside=('fl','rl') if direction=='left' else ('fr','rr')
    for frame in gait['trajectory']['frames']:
        phase=frame['phase'];positions=frame['positions']
        weights={leg:math.exp(4*(math.cos(2*math.pi*(phase-((1+p['duty_factor'])/2-p['phase_offsets'][leg])+.04))-1)) for leg in p['phase_offsets']}
        body_x=p['weight_shift_x_m']*sum(w*(1 if leg.startswith('r') else -1) for leg,w in weights.items())/sum(weights.values())
        for leg in inside:
            h,k=positions[leg+'_hip'],positions[leg+'_knee']
            point=fk(profile,leg,h,k);center=(.17 if leg.startswith('f') else -.2)-body_x
            point[0]=center+ratio*(point[0]-center)
            h,k=ik(profile,leg,point,reference=(h,k))
            positions[leg+'_hip']=float(h);positions[leg+'_knee']=float(k)
        for name,value in positions.items():
            spec=profile['joints'][name]
            if not spec['min_rad']+.03<=value<=spec['max_rad']-.03:raise ValueError(name+' signed turn violates command margin')
    for name in gait['joints']:
        values=[f['positions'][name] for f in gait['trajectory']['frames']]
        gait['joints'][name].update(offset_rad=(min(values)+max(values))/2,amplitude_rad=(max(values)-min(values))/2)
    gait['id']='research-turn-'+direction
    gait['metadata'].update(research_only=True,requested_turn=direction,inner_ratio=ratio,
        target_slew_rad_s=5.,allow_turning=False,
        command_semantics='Baked research trajectory: simulate with forward sampler only; no controller deployment')
    return validate_gait(gait)

def assess(metrics,direction):
    sign=1 if direction=='left' else -1
    rate=sign*metrics['unwrapped_heading_change_deg']/metrics['measured_interval_s']
    drift=math.hypot(metrics['forward_displacement_m'],metrics['lateral_displacement_m'])/metrics['measured_interval_s']
    gates={'no_fall':not metrics['fallen'],'feet_upright':metrics['feet_never_inverted'],
           'joint_clearance':metrics['minimum_joint_limit_margin_rad']>=.02,
           'body_tilt':metrics['maximum_body_tilt_deg']<=15.,
           'foot_lift':metrics['foot_lift']['all_feet_lift'],
           'correct_direction':sign*metrics['unwrapped_heading_change_deg']>3.,
           'enough_cycles':metrics['foot_lift']['complete_cycles']>=3}
    valid=all(gates.values())
    # Net drift is not total path length or an in-place-turn guarantee.
    score=rate-10*drift if valid else -1000.-sum(not v for v in gates.values())
    return dict(valid=valid,gates=gates,score=score,requested_yaw_rate_deg_s=rate,net_translation_rate_m_s=drift)

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--direction',choices=['left','right'],required=True)
    ap.add_argument('--seed',type=int,required=True)
    ap.add_argument('--random',type=int,default=12);ap.add_argument('--hill',type=int,default=12)
    ap.add_argument('--out',required=True);args=ap.parse_args()
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    profile=json.loads((ROOT/'models/cad_clearance/profile.json').read_text())
    sources=['scripts/optimize_turning.py','me193/sim/runner.py','me193/sim/clearance.py',
             'me193/sim/quadruped.py','me193/cad/kinematics.py','me193/shared.py',
             'me193/trajectory.py','models/cad_clearance/robot.xml','models/cad_clearance/profile.json']
    manifest=dict(direction=args.direction,seed=args.seed,random_evaluations=args.random,
        hill_evaluations=args.hill,warm_start_evaluations=1,duration_s=20.,settle_s=5.,
        bounds=BOUNDS,baseline=BASE,objective='signed unwrapped yaw deg/s minus 10 * net translation m/s; hard stability/lift/direction gates',
        hill_sigma_initial=.16,hill_sigma_min=.025,hill_sigma_max=.3,
        sources={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in sources})
    if (out/'manifest.json').exists() and json.loads((out/'manifest.json').read_text())!=json.loads(json.dumps(manifest)):
        raise ValueError('Study inputs changed; choose fresh output')
    write(out/'manifest.json',manifest)
    for f in sources:
        dest=out/'sources'/f;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes((ROOT/f).read_bytes())
    rng=np.random.default_rng(args.seed);rows=[];best=None;rejections=[]
    def evaluate(p,stage,index):
        nonlocal best
        gait=make_turn(profile,p,args.direction)
        folder=out/f'{stage}_{index:03d}';folder.mkdir(exist_ok=True)
        if (folder/'metrics.json').exists():
            assert json.loads((folder/'gait.json').read_text())==gait
            m=json.loads((folder/'metrics.json').read_text())
        else:
            m=run_trial(gait,ROOT/'models/cad_clearance/robot.xml',duration=20,settle=5,
                        paddle_slew_rad_s=5,initial_sole_clearance_m=.003)
            write(folder/'gait.json',gait);write(folder/'metrics.json',m)
        row=dict(stage=stage,iteration=index,parameters=p,trial=folder.name,**assess(m,args.direction))
        if best is None or row['score']>best['score']:best=copy.deepcopy(row)
        row['best_score']=best['score'];row['best_valid_yaw_rate_deg_s']=best['requested_yaw_rate_deg_s'] if best['valid'] else None
        rows.append(row);write(out/'history.json',rows);write(out/'best.json',best)
        print(args.direction,args.seed,stage,index,'rate',round(row['requested_yaw_rate_deg_s'],3),'valid',row['valid'],'best',round(best['requested_yaw_rate_deg_s'],3),flush=True)
        return row
    evaluate(copy.deepcopy(BASE),'baseline',0)
    sigma=.16
    for stage,count in [('random',args.random),('hill',args.hill)]:
        for index in range(count):
            for attempt in range(500):
                p={}
                for key,(lo,hi) in BOUNDS.items():
                    p[key]=float(rng.uniform(lo,hi)) if stage=='random' else float(np.clip(best['parameters'][key]+rng.normal(0,sigma)*(hi-lo),lo,hi))
                try:make_turn(profile,p,args.direction);break
                except ValueError as error:
                    rejections.append(dict(stage=stage,iteration=index,attempt=attempt,parameters=p,reason=str(error)))
                    write(out/'rejected_proposals.json',rejections)
            else:raise RuntimeError('No feasible proposal after 500 attempts')
            previous=best['score'];row=evaluate(p,stage,index)
            if stage=='hill':sigma=float(np.clip(sigma*(1.15 if row['score']>previous else .9),.025,.3))
    write(out/'complete.json',dict(physics_evaluations=len(rows),rejected_ik_proposals=len(rejections),best=best))

if __name__=='__main__':main()

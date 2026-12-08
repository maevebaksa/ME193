"""Long-run validation and rendered evidence for the independently optimized turns."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse
import json
import math
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts.optimize_turning import assess,write
from me193.sim.runner import run_trial
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
STUDY=ROOT/'artifacts/cad_turn_optimization'

def replay(gait,folder,duration,video=False,pad_friction=None):
    if (folder/'metrics.json').exists():
        assert json.loads((folder/'gait.json').read_text())==gait
        m=json.loads((folder/'metrics.json').read_text())
        assert m['duration_s']==duration and m['pad_friction']==(pad_friction or {})
        if video:assert (folder/'gait.mp4').exists()
        return m
    return run_trial(gait,ROOT/'models/cad_clearance/robot.xml',duration=duration,settle=5,
        record_dir=folder,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,
        video=video,pad_friction=pad_friction)

def path_metrics(folder,metrics):
    rows=np.genfromtxt(folder/'telemetry.csv',delimiter=',',names=True)
    rows=rows[rows['time_s']>=metrics['settle_s']]
    points=np.column_stack((rows['com_x_m'],rows['com_y_m']))
    length=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())
    excursion=float(np.linalg.norm(points-points[0],axis=1).max())
    yaw=abs(math.radians(metrics['unwrapped_heading_change_deg']))
    return dict(centroid_planar_path_length_m=length,maximum_excursion_m=excursion,
                path_length_per_yaw_radian_m=length/yaw if yaw>1e-9 else None,
                note='50 Hz centroid path includes gait oscillation; not a fitted turn radius or an in-place guarantee.')

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--direction',choices=['left','right'],required=True)
    p.add_argument('--render-alternative',action='store_true');args=p.parse_args()
    out=STUDY/'validation'/args.direction;out.mkdir(parents=True,exist_ok=True)
    candidates=[]
    for seed in (19381,19382):
        study=STUDY/f'{args.direction}_seed{seed}'
        complete=json.loads((study/'complete.json').read_text());best=complete['best']
        assert best['valid']
        gait=json.loads((study/best['trial']/'gait.json').read_text())
        folder=out/f'seed{seed}_60s';m=replay(gait,folder,60)
        row=dict(seed=seed,source=(study/best['trial']).relative_to(ROOT).as_posix(),
                 trial=folder.relative_to(ROOT).as_posix(),short_trial=best,**assess(m,args.direction),
                 path=path_metrics(folder,m))
        candidates.append(row);write(out/'candidates.json',candidates)
        print(args.direction,seed,'60s',row['requested_yaw_rate_deg_s'],'valid',row['valid'],flush=True)
    valid=[r for r in candidates if r['valid']]
    if not valid:raise RuntimeError('No turn survived long-run validation; do not promote short-trial results')
    best=max(valid,key=lambda r:r['score']);gait=json.loads((ROOT/best['trial']/'gait.json').read_text())
    write(out/'selected.json',best)
    original=STUDY/f'{args.direction}_seed19381'/'baseline_000'/'gait.json'
    m=replay(json.loads(original.read_text()),out/'baseline_60s',60)
    write(out/'baseline_summary.json',dict(**assess(m,args.direction),path=path_metrics(out/'baseline_60s',m)))
    movie=out/'video_30s';m=replay(gait,movie,30,video=True)
    write(out/'video_summary.json',dict(**assess(m,args.direction),path=path_metrics(movie,m)))
    sensitivity=[]
    for mu in (.64,.96):
        folder=out/f'friction_{mu:.2f}_30s'
        friction={leg+'_foot':[mu,.005,.0001] for leg in ('fl','fr','rl','rr')}
        m=replay(gait,folder,30,pad_friction=friction)
        row=dict(sliding_friction=mu,**assess(m,args.direction),path=path_metrics(folder,m))
        sensitivity.append(row);write(out/'friction_sensitivity.json',sensitivity)
        print(args.direction,'friction',mu,row['requested_yaw_rate_deg_s'],'valid',row['valid'],flush=True)
    write(out/'complete.json',dict(selected=best,validation_complete=True,
          hardware_qualified=False,controller_published=False,
          limitation='Flat-ground numerical qualification only; entry transitions, full CAD sweep and physical feedback remain required.'))
    if args.render_alternative:
        for candidate in valid:
            if candidate['seed']==best['seed']:continue
            alternative=json.loads((ROOT/candidate['trial']/'gait.json').read_text())
            folder=out/f"alternative_seed{candidate['seed']}_video_30s"
            metrics=replay(alternative,folder,30,video=True)
            write(folder/'turn_summary.json',dict(**assess(metrics,args.direction),path=path_metrics(folder,metrics),
                note='Numerically validated alternative; selected-turn exact CAD audit does not cover this different gait.'))

if __name__=='__main__':main()

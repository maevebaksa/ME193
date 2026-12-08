"""Compare current pivot commands and differential-stride arcs; no hardware changes."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import copy
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.shared import sample_gait,validate_gait
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'artifacts/cad_turning_research'


def write(path,value):path.write_text(json.dumps(value,indent=2)+'\n',encoding='utf-8')


def main():
    OUT.mkdir(exist_ok=True)
    study=ROOT/'artifacts/cad_lift_search/cad_filtered_optimizer'
    profile=json.loads((ROOT/'models/cad_clearance/profile.json').read_text())
    bases=[('crawl',json.loads((study/'baseline_sources/manifest.json').read_text())['parameters'],json.loads((study/'baseline_60s/gait.json').read_text())),
           ('straight_trot',json.loads((study/'leg_source.json').read_text())['parameters'],json.loads((study/'leg_finalist.json').read_text())),
           ('fast_trot',json.loads((ROOT/'artifacts/cad_clearance_extras/candidate_source.json').read_text())['parameters'],json.loads((ROOT/'artifacts/cad_clearance_extras/candidate_60s/gait.json').read_text()))]
    files=['me193/sim/runner.py','me193/sim/clearance.py','me193/sim/quadruped.py','me193/shared.py','me193/trajectory.py','scripts/research_turning.py','models/cad_clearance/robot.xml','models/cad_clearance/profile.json']
    manifest={'classification':'Twelve fixed-command research trials, not an optimizer or hardware qualification',
              'duration_s':20,'settle_s':5,'initial_sole_clearance_m':.003,'target_slew_rad_s':5,
              'sources':{f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in files},
              'baseline_gaits':{name:gait for name,params,gait in bases}}
    if (OUT/'manifest.json').exists() and json.loads((OUT/'manifest.json').read_text())!=manifest:
        raise ValueError('Preserve prior research inputs before changing this study')
    write(OUT/'manifest.json',manifest)
    for f in files:
        destination=OUT/'sources'/f;destination.parent.mkdir(parents=True,exist_ok=True);destination.write_bytes((ROOT/f).read_bytes())
    results=[]
    for name,params,original in bases:
        for mode in ('runtime_pivot','short_inner_stride'):
            for direction in ('left','right'):
                key=f'{name}_{mode}_{direction}';folder=OUT/key;folder.mkdir(exist_ok=True)
                if mode=='runtime_pivot':
                    gait=copy.deepcopy(original)
                    for frame in gait['trajectory']['frames']:
                        frame['positions']=sample_gait(original,frame['phase']/original['frequency_hz'],command=direction)
                    for t in np.linspace(0,2/original['frequency_hz'],301):
                        a=sample_gait(original,float(t),command=direction);b=sample_gait(gait,float(t))
                        assert max(abs(a[j]-b[j]) for j in a)<1e-10
                else:
                    p=copy.deepcopy(params)
                    p.update(left_stroke_scale=.5 if direction=='left' else 1.,right_stroke_scale=.5 if direction=='right' else 1.)
                    try:gait=make_quadruped_gait(profile,**p)
                    except ValueError as error:
                        results.append(dict(case=key,invalid=True,reason=str(error)));write(OUT/'summary.json',results);continue
                gait['metadata'].update(target_slew_rad_s=5.,research_only=True,requested_turn=direction)
                gait=validate_gait(gait)
                if (folder/'metrics.json').exists():
                    assert json.loads((folder/'gait.json').read_text())==gait
                    metrics=json.loads((folder/'metrics.json').read_text())
                else:metrics=run_trial(gait,'models/cad_clearance/robot.xml',duration=20,settle=5,initial_sole_clearance_m=.003,paddle_slew_rad_s=5,record_dir=folder)
                yaw=metrics['unwrapped_heading_change_deg'];expected=1 if direction=='left' else -1
                stable=not metrics['fallen'] and metrics['feet_never_inverted'] and metrics['minimum_joint_limit_margin_rad']>=.02 and metrics['maximum_body_tilt_deg']<=15
                row=dict(case=key,mode=mode,direction=direction,base=name,invalid=False,
                         yaw_deg=yaw,yaw_rate_deg_s=yaw/metrics['measured_interval_s'],
                         expected_yaw_sign=expected,correct_turn_direction=expected*yaw>3,
                         stable_numeric=stable,all_feet_lift=metrics['foot_lift']['all_feet_lift'],metrics=metrics)
                results.append(row);write(OUT/'summary.json',results)
                print(key,'yaw',round(yaw,3),'tilt',round(metrics['maximum_body_tilt_deg'],3),'stable',stable,'lift',row['all_feet_lift'],flush=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    good=[r for r in results if not r['invalid']]
    fig,axes=plt.subplots(2,1,figsize=(13,8),layout='constrained')
    labels=[r['case'].replace('_',' ') for r in good];x=np.arange(len(good))
    axes[0].bar(x,[r['yaw_rate_deg_s'] for r in good],color=['#218579' if r['stable_numeric'] and r['correct_turn_direction'] else '#bb6049' for r in good]);axes[0].axhline(0,color='black',linewidth=.8)
    axes[0].set(ylabel='Signed yaw rate (degrees/s)',title='Left requested positive; right requested negative. Red = failed direction or stability gate.')
    axes[1].bar(x,[r['metrics']['maximum_body_tilt_deg'] for r in good]);axes[1].set(ylabel='Maximum body tilt (degrees)',xticks=x,xticklabels=labels)
    axes[0].set_xticks([]);axes[1].tick_params(axis='x',rotation=55,labelsize=8)
    fig.suptitle('Turning research: fixed 20-second trials, 5 seconds settling; no controller behavior changed')
    fig.savefig(OUT/'turning_comparison.png',dpi=170);plt.close(fig)


if __name__=='__main__':main()

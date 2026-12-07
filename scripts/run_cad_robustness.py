# HISTORICAL rigid-foot workflow. Current physics: run_quadruped_study.py, run_passive_extras.py and build_milestone_folders.py.
"""Hold a finalist gait fixed while sweeping nine unmeasured foot-friction cases."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.shared import validate_gait
from me193.sim.runner import run_trial


def write(path,value):
    Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gait',required=True)
    parser.add_argument('--model',default='models/cad/robot.xml')
    parser.add_argument('--profile',default='models/cad/profile.json')
    parser.add_argument('--out',default='artifacts/cad_robustness')
    parser.add_argument('--slew',type=float,default=1.,help='Explicit deployed target rate cap in rad/s, applied unchanged to every case')
    args=parser.parse_args()
    gait_path,model_path,profile_path=map(Path,(args.gait,args.model,args.profile))
    gait=validate_gait(json.loads(gait_path.read_text()))
    profile=json.loads(profile_path.read_text())
    if profile['model_id']!=gait['model_id']:
        raise ValueError('Finalist gait and CAD profile model IDs differ')
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    manifest={'gait_id':gait['id'],'gait_sha256':hashlib.sha256(gait_path.read_bytes()).hexdigest(),
        'model_sha256':hashlib.sha256(model_path.read_bytes()).hexdigest(),
        'profile_sha256':hashlib.sha256(profile_path.read_bytes()).hexdigest(),
        'runner_sha256':hashlib.sha256(Path('me193/sim/runner.py').read_bytes()).hexdigest(),
        'front_sliding_coefficients':[.6,.8,1.], 'rear_sliding_coefficients':[.05,.1,.25],
        'torsional_coefficient':.005,'rolling_coefficient':.0001,
        'duration_s':30.,'settle_s':5.,'paddle_slew_rad_s':args.slew,'servo_bus_voltage_v':6,
        'hardware_validated':False,'retuning_between_cases':False,
        'foot_surface_assumption':'Friction applies to the entire foot collision proxy, including edges; user confirmed edge pad coverage. Coefficients remain unmeasured assumptions.',
        'interpretation':'Unmeasured contact sensitivity cases; not probability samples or certified friction bounds. Mass, gait, voltage and target slew are held constant.'}
    if (out/'manifest.json').exists() and json.loads((out/'manifest.json').read_text())!=manifest:
        raise ValueError('Robustness inputs changed; choose a new output directory')
    write(out/'manifest.json',manifest);write(out/'gait.json',gait)
    rows=[]
    for front in manifest['front_sliding_coefficients']:
        for rear in manifest['rear_sliding_coefficients']:
            case=f'front_{front:.2f}_rear_{rear:.2f}'
            destination=out/case
            friction={name:[front if leg in ('fl','fr') else rear,.005,.0001] for leg,name in profile['foot_geoms'].items()}
            if (destination/'metrics.json').exists():
                metrics=json.loads((destination/'metrics.json').read_text())
            else:
                print('Friction sensitivity:',case,flush=True)
                metrics=run_trial(gait,model_path,duration=30.,settle=5.,record_dir=destination,
                    pad_friction=friction,paddle_slew_rad_s=args.slew)
            positive=not metrics['fallen'] and all(metrics.get(key) is not None and metrics[key]>0 for key in
                ('speed_m_s','phase_aligned_speed_m_s','phase_aligned_base_speed_m_s'))
            straight=abs(metrics.get('final_heading_change_deg',float('inf'))) <=15 and metrics.get('maximum_heading_error_deg',float('inf'))<=20 and abs(metrics['lateral_displacement_m'])<=max(.02,.2*metrics['forward_displacement_m'])
            margin_ok=metrics.get('minimum_joint_limit_margin_rad',-1)>=.02
            rows.append({'case':case,'front_sliding':front,'rear_sliding':rear,
                'whole_body_com_speed_cm_s':100*metrics['speed_m_s'],
                'phase_aligned_com_speed_cm_s':100*metrics['phase_aligned_speed_m_s'],
                'phase_aligned_base_speed_cm_s':100*metrics['phase_aligned_base_speed_m_s'],
                'completed_cycles':metrics['completed_gait_cycles'],'fallen':metrics['fallen'],
                'lateral_displacement_m':metrics['lateral_displacement_m'],
                'final_heading_change_deg':metrics.get('final_heading_change_deg'),
                'maximum_heading_error_deg':metrics.get('maximum_heading_error_deg'),
                'minimum_joint_limit_margin_rad':metrics.get('minimum_joint_limit_margin_rad'),
                'positive_upright_straight':positive and straight and margin_ok,
                'absolute_mechanical_work_J':metrics['absolute_mechanical_work_J'],
                'mean_absolute_mechanical_power_W':metrics['absolute_mechanical_work_J']/metrics['measured_interval_s'],
                'positive_upright':positive})
            print(case,'base',rows[-1]['phase_aligned_base_speed_cm_s'],'cm/s; positive upright',positive,flush=True)
    summary={'manifest':manifest,'cases':rows,
        'positive_upright_cases':sum(row['positive_upright'] for row in rows),
        'positive_upright_straight_cases':sum(row['positive_upright_straight'] for row in rows),
        'total_cases':len(rows),'fallen_cases':sum(row['fallen'] for row in rows),
        'phase_aligned_base_speed_range_cm_s':[min(row['phase_aligned_base_speed_cm_s'] for row in rows),max(row['phase_aligned_base_speed_cm_s'] for row in rows)],
        'all_tested_cases_positive_upright':all(row['positive_upright'] for row in rows),
        'note':'All nine results are retained. This sweep changes only assumed foot friction; it does not establish actual floor friction or optimize the gait separately for each surface.'}
    write(out/'summary.json',summary)
    with (out/'friction_sensitivity.csv').open('w',newline='',encoding='utf-8') as handle:
        writer=csv.DictWriter(handle,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    plot(rows,out)
    print(json.dumps({key:summary[key] for key in ('positive_upright_cases','total_cases','fallen_cases','phase_aligned_base_speed_range_cm_s')},indent=2),flush=True)


def plot(rows,out):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    front=sorted({r['front_sliding'] for r in rows});rear=sorted({r['rear_sliding'] for r in rows})
    values=np.array([[next(r['phase_aligned_base_speed_cm_s'] for r in rows if r['front_sliding']==f and r['rear_sliding']==b) for b in rear] for f in front])
    fig,ax=plt.subplots(figsize=(8,5))
    maximum=max(.001,float(np.max(np.abs(values))))
    image=ax.imshow(values,cmap='RdYlGn',vmin=-maximum,vmax=maximum,origin='lower',aspect='auto')
    for i,f in enumerate(front):
        for j,b in enumerate(rear):
            row=next(r for r in rows if r['front_sliding']==f and r['rear_sliding']==b)
            suffix='\nFELL' if row['fallen'] else '\nnot forward' if not row['positive_upright'] else '\ncurved/drifting' if not row['positive_upright_straight'] else ''
            ax.text(j,i,f"{values[i,j]:+.4f}{suffix}",ha='center',va='center',fontsize=11)
    ax.set_xticks(range(len(rear)),rear);ax.set_yticks(range(len(front)),front)
    ax.set(xlabel='Assumed rear sliding friction',ylabel='Assumed front sliding friction',
           title='Fixed finalist gait: 30 s contact sensitivity\nPhase-aligned base speed (cm/s), 5 s settling')
    fig.colorbar(image,ax=ax,label='cm/s');fig.tight_layout();fig.savefig(out/'friction_sensitivity.png',dpi=170);plt.close(fig)


if __name__=='__main__':main()

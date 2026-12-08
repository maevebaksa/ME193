"""Render measured crawl/posture comparisons without changing or promoting gaits."""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[key]='1'
import csv
import hashlib
import json
from pathlib import Path
import shutil
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.run_crawl_comparison import qualified
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
OUT=ROOT/'artifacts/cad_lift_search/crawl_comparison'


def main():
    report=json.loads((OUT/'summary.json').read_text());balance=json.loads((OUT/'balance/summary.json').read_text())
    fig,ax=plt.subplots(figsize=(10,5));x=np.arange(3)
    for offset,pose,color in ((-.18,'extended','#6c91bf'),(.18,'tucked','#dc8c48')):
        rows=[next(r for r in report['trials'] if r['arm_pose']==pose and r['target_slew_rad_s']==cap) for cap in (3.,4.,5.)]
        values=[r['metrics']['speed_cm_s'] for r in rows]
        ax.bar(x+offset,values,.36,label=pose,color=color)
        for xx,value in zip(x+offset,values):ax.text(xx,value+.04,f'{value:.3f}',ha='center',fontsize=10)
    ax.set(xticks=x,xticklabels=['3','4','5'],xlabel='Software target-rate cap(rad/s); unchanged6V motors',ylabel='Whole-body COM speed(cm/s)',ylim=(0,5.6),title='Matched30s crawl trials: arm posture and target-rate cap')
    ax.legend();ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    fig.text(.5,.015,'5s settling;3mm initial sole clearance; all-foot assumed friction0.8. All six pass30s direction gates, none meets true-lift contract.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.06,1,1));fig.savefig(OUT/'matched_30s_comparison.png',dpi=170);plt.close(fig)
    trials=[]
    for folder in sorted(list(OUT.glob('*_60s'))+list((OUT/'balance').glob('*_60s'))):
        metrics=json.loads((folder/'metrics.json').read_text());gait=json.loads((folder/'gait.json').read_text())
        label=folder.name.replace('_60s','').replace('_',' ')
        trials.append(dict(label=label,evidence_directory=folder.relative_to(ROOT).as_posix(),metrics=metrics,gait=gait,qualified=qualified(metrics)))
    fig,ax=plt.subplots(figsize=(11,6))
    values=[r['metrics']['speed_cm_s'] for r in trials]
    bars=ax.barh([r['label'] for r in trials],values,color=['#218579' if r['qualified'] else '#ad6666' for r in trials])
    for bar,row in zip(bars,trials):ax.text(bar.get_width()+.025,bar.get_y()+bar.get_height()/2,f"{row['metrics']['speed_cm_s']:.3f} {'PASS' if row['qualified'] else 'FAIL'}",va='center',fontsize=10)
    ax.set(xlabel='Signed whole-body COM speed(cm/s)',xlim=(0,max(values)+1),title='60s verification: faster drifting trials are rejected');ax.grid(axis='x',alpha=.2);ax.set_axisbelow(True)
    fig.tight_layout();fig.savefig(OUT/'long_verification_comparison.png',dpi=170);plt.close(fig)
    mass=report['mass_properties'];labels=('extended','tucked')
    moments=np.array([np.diag(mass[key]['inertia_about_com_world_kg_m2']) for key in labels]);delta=1000*(np.array(mass['tucked']['initial_com_base_frame_m'])-mass['extended']['initial_com_base_frame_m']);change=100*(moments[1]/moments[0]-1)
    fig,axes=plt.subplots(1,2,figsize=(11,5))
    axes[0].bar(x-.18,moments[0],.36,label='Extended(0,0)',color='#6c91bf');axes[0].bar(x+.18,moments[1],.36,label='Tucked(-0.6,-0.6)',color='#dc8c48')
    for i,value in enumerate(change):axes[0].text(i,max(moments[:,i])+.003,f'{value:+.1f}%',ha='center')
    axes[0].set(xticks=x,xticklabels=['Roll X','Pitch Y','Yaw Z'],ylabel='Inertia about whole-robot COM(kg m²)',ylim=(0,.09));axes[0].legend(fontsize=9)
    axes[1].bar(x,delta,color=['#6c91bf','#999999','#dc8c48']);axes[1].axhline(0,color='black',linewidth=.8)
    for i,value in enumerate(delta):axes[1].text(i,value+(1 if value>=0 else -2.5),f'{value:+.2f}',ha='center')
    axes[1].set(xticks=x,xticklabels=['Forward X','Left Y','Up Z'],ylabel='COM shift with tucked arms(mm)',ylim=(-15,23))
    for ax in axes:ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    fig.suptitle('Arm pose at the actual published-crawl phase0 leg configuration')
    fig.text(.5,.015,'Same mass and leg pose; body/world-aligned axes at initialization, not principal moments. Static properties alone do not predict speed or stability.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.06,1,.95));fig.savefig(OUT/'actual_crawl_arm_inertia.png',dpi=170);plt.close(fig)
    with (OUT/'verification_60s.csv').open('w',newline='',encoding='utf-8') as handle:
        writer=csv.writer(handle);writer.writerow(['case','COM_cm_s','phase_base_cm_s','final_yaw_deg','maximum_heading_deg','lateral_m','forward_m','min_active_margin_rad','qualified','all_feet_lift','source'])
        for row in trials:
            m=row['metrics'];writer.writerow([row['label'],m['speed_cm_s'],100*m['phase_aligned_base_speed_m_s'],m['final_heading_change_deg'],m['maximum_heading_error_deg'],m['lateral_displacement_m'],m['forward_displacement_m'],m['minimum_joint_limit_margin_rad'],row['qualified'],m['foot_lift']['all_feet_lift'],row['evidence_directory']])
    winner=balance['winner'];reference=next(r for r in trials if r['label']=='extended cap 3');improvement=100*(winner['metrics']['speed_m_s']/reference['metrics']['speed_m_s']-1)
    body=['# Matched existing-crawl comparison','',
        'All runs use the same6V motor envelope, v3 CAD model, all-foot assumed friction0.8,3mm minimum initial sole clearance, and5s settling. Only arm posture, software target-rate cap and the four explicitly recorded small balance variants change. Original published gait and original trial traces are preserved.',
        '',f"Best qualified60s case: **extended arms,5rad/s target cap; COM{winner['metrics']['speed_cm_s']:.6f}cm/s**. Matched extended cap3 reference:{reference['metrics']['speed_cm_s']:.6f}cm/s. Improvement:{improvement:.3f}%. This is a deterministic matched experiment, not a statistically established hardware gain.",
        '', 'Tucked-arm cases were faster by raw COM speed but failed long directional limits. Four bounded±2/±4% left-joint trajectory scalings, anchored at phase0, also failed60s qualification. They are rejected results, not recommended gaits. All cases fail the true-lift contract; these remain crawl/propulsion comparisons.',
        '', 'The3/4/5rad/s values limit target changes; they do not replace the physical6V torque-speed envelope. The static inertia plot uses the actual crawl phase0 leg pose, so its absolute moments differ from the separate representative-lift-posture geometry figure. COM shifts are body-frame changes; plotted inertia axes are not principal axes.',
        '', '|60s case|COM(cm/s)|Final yaw(deg)|Lateral(m)|Qualified|','|---|---:|---:|---:|---|']
    for row in trials:
        m=row['metrics'];body.append(f"|{row['label']}|{m['speed_cm_s']:.6f}|{m['final_heading_change_deg']:.3f}|{m['lateral_displacement_m']:.4f}|{row['qualified']}|")
    body+=['','No gait is published by these scripts. Qualification combines positive signed COM and phase-base progress, uprightness, endpoint≤15deg/max≤20deg heading, lateral≤max(.02m,.2forward), active-joint margin≥.02rad, and no inverted feet. True-lift qualification is reported separately.']
    (OUT/'README.md').write_text('\n'.join(body)+'\n',encoding='utf-8')
    shutil.copyfile(__file__,OUT/'sources/scripts/plot_crawl_comparison.py')
    source_files=['summary.json','balance/summary.json','mass_properties.json','sources/scripts/plot_crawl_comparison.py']
    provenance={name:hashlib.sha256((OUT/name).read_bytes()).hexdigest() for name in source_files}
    (OUT/'plot_sources.json').write_text(json.dumps(provenance,indent=2)+'\n',encoding='utf-8')
    print('Comparison figures/CSV/README complete; matched improvement',improvement,flush=True)


if __name__=='__main__':main()

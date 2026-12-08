"""Plot CAD-mass inertia comparison at identical leg positions (no dynamics)."""
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    source=Path('artifacts/cad_lift_search/arm_geometry/com_inertia_comparison.json')
    rows=json.loads(source.read_text())
    matched=[r for r in rows if r['rear_x_m']==-.08 and r['front_x_m']==.17 and r['stance_z_m']==-.18]
    extended=next(r for r in matched if r['arm_pose']==dict(arm_l=0.,arm_r=0.))
    tucked=next(r for r in matched if r['arm_pose']==dict(arm_l=-.6,arm_r=-.6))
    assert all(extended['gait_initial_positions'][n]==tucked['gait_initial_positions'][n]
               for n in extended['gait_initial_positions'] if not n.startswith('arm_'))
    moments=np.array([np.diag(r['inertia_com_kg_m2']) for r in (extended,tucked)])
    delta_mm=1000*(np.array(tucked['com_base_m'])-extended['com_base_m'])
    change=100*(moments[1]/moments[0]-1)
    fig,axes=plt.subplots(1,2,figsize=(11,4.5),gridspec_kw={'width_ratios':[1.45,1]})
    x=np.arange(3)
    axes[0].bar(x-.18,moments[0],.36,label='Extended (0, 0 rad)',color='#6c91bf')
    axes[0].bar(x+.18,moments[1],.36,label='Tucked (−0.6, −0.6 rad)',color='#dc8c48')
    for i,value in enumerate(change):
        axes[0].text(i,max(moments[:,i])+.003,f'{value:+.1f}%',ha='center',fontsize=11)
    axes[0].set(xticks=x,xticklabels=['Roll: X','Pitch: Y','Yaw: Z'],ylabel='Whole-robot inertia about COM (kg m²)',ylim=(0,.085))
    axes[0].legend(frameon=False,loc='upper left',fontsize=9)
    axes[1].bar(x,delta_mm,color=['#6c91bf','#999999','#dc8c48'])
    axes[1].axhline(0,color='#333333',linewidth=.8)
    axes[1].set(xticks=x,xticklabels=['Forward X','Left Y','Up Z'],ylabel='COM shift when tucked (mm)',ylim=(-15,23))
    for i,value in enumerate(delta_mm):
        axes[1].text(i,value+(1 if value>=0 else -2.5),f'{value:+.1f}',ha='center')
    for ax in axes:
        ax.spines[['top','right']].set_visible(False)
        ax.grid(axis='y',alpha=.2)
        ax.set_axisbelow(True)
    fig.suptitle('Pulling the gripper inward changes stability as well as inertia',fontsize=14)
    fig.text(.5,.015,'Identical leg pose; CAD-derived mass model. Body-aligned axes through COM, not principal axes.\nStatic pose comparison; gait speed must be measured separately.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.09,1,.95))
    fig.savefig(source.parent/'arm_inertia_comparison.png',dpi=170)
    plt.close(fig)
    summary=dict(source=str(source),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                 total_mass_kg=extended['total_mass_kg'],fixed_leg_pose={k:v for k,v in extended['gait_initial_positions'].items() if not k.startswith('arm_')},
                 extended=extended,tucked=tucked,com_shift_mm=delta_mm.tolist(),
                 body_axis_moment_change_percent=dict(zip(('roll_X','pitch_Y','yaw_Z'),change.tolist())),
                 interpretation='Tuck reduces pitch/yaw inertia, increases roll inertia and raises COM. This static comparison alone does not predict speed or stability.')
    (source.parent/'arm_inertia_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:summary[k] for k in ('com_shift_mm','body_axis_moment_change_percent')}))


if __name__=='__main__':
    main()

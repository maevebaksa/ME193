"""Plot long-trial constrained results with the changed reference assumption explicit."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
OLD={'forward':'artifacts/cad_motor_reserve_v1/holdouts/forward_grid06_60s',
     'left':'artifacts/cad_motor_reserve_v1/holdouts/left_local_best_60s',
     'right':'artifacts/cad_motor_reserve_v1/turns/right_rear_hill/verification_60s'}


def main():
    study=ROOT/'artifacts/cad_timed_reserve_v2'
    selected=json.loads((study/'final_selection.json').read_text())
    fig,axes=plt.subplots(1,3,figsize=(13,5),layout='constrained')
    data={}
    for ax,kind in zip(axes,('forward','left','right')):
        old=json.loads((ROOT/OLD[kind]/'metrics.json').read_text())
        new=json.loads((ROOT/selected['winners'][kind]['trial']/'metrics.json').read_text())
        def speed(m): return m['speed_cm_s'] if kind=='forward' else abs(m['unwrapped_heading_change_deg'])/m['measured_interval_s']
        values=[speed(old),speed(new)]
        bars=ax.bar(['Held-endpoint\nconstrained study','Timed-reference\noptimized study'],values,color=['#777777','#168aad'])
        for bar,value in zip(bars,values):ax.annotate(f'{value:.3f}',(bar.get_x()+bar.get_width()/2,value),xytext=(0,5),textcoords='offset points',ha='center')
        ax.set_ylim(0,max(values)*1.22)
        ax.set(title=kind.title(),ylabel='Forward speed (cm/s)' if kind=='forward' else 'Turn rate (degrees/s)')
        ax.grid(axis='y',alpha=.2)
        data[kind]=dict(held_endpoint_60s=values[0],timed_optimized_60s=values[1],
            note='Both 60 s trials with 5 s settling; controller-reference assumption changed. This is not an isolated optimization-effect estimate.')
    fig.suptitle('Sustained constrained results: 60 s trials, five seconds settling\nDifferent servo-reference assumptions; original speed-only system is preserved separately',fontsize=13)
    fig.savefig(study/'figures/long_trial_comparison.png',dpi=160);plt.close(fig)
    (study/'figures/long_trial_comparison.json').write_text(json.dumps(data,indent=2)+'\n')


if __name__=='__main__': main()

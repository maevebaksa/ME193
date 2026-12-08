"""Visualize fixed-command diagnostic experiments, separate from optimization."""
import csv
import argparse
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',default='artifacts/cad_speed_diagnosis/actuator_sensitivity')
    out=Path(parser.parse_args().out)
    rows=json.loads((out/'summary.json').read_text())
    labels={'nominal':'Nominal model','double_position_gain':'Position gain ×2',
            'half_velocity_gain':'Velocity gain ×0.5','alternate_6V_stall_rating':'Alternate 6 V stall rating',
            'braking_current_limit':'Alternate braking envelope','idealized_actuator_diagnostic':'Idealized actuators (unrealistic)'}
    names={'crawl':'Sliding crawl','lift':'Gentle lifting walk','large_fast_lift':'90 mm stride · 0.8 Hz'}
    fig,axes=plt.subplots(1,3,figsize=(14,5.5),sharey=True)
    for ax,(family,title) in zip(axes,names.items()):
        values=[r for r in rows if r['family']==family]
        for y,r in enumerate(values):
            valid=r['qualified_direction']
            color='#248b82' if r['case']=='nominal' else ('#718ca8' if valid else '#ba6353')
            bar=ax.barh(y,r['speed_cm_s'],color=color,hatch='//' if not valid else None)
            ax.text(r['speed_cm_s']+.12,y,f"{r['speed_cm_s']:.2f}"+(' ×' if not valid else ''),va='center',fontsize=10)
        ax.set_title(title,fontsize=12)
        ax.set(yticks=range(len(labels)),yticklabels=list(labels.values()),xlim=(0,10.5),xlabel='Measured COM speed (cm/s)')
        ax.spines[['top','right']].set_visible(False);ax.grid(axis='x',alpha=.2);ax.set_axisbelow(True)
    axes[0].invert_yaxis()
    fig.suptitle('What changes when actuator assumptions change?',fontsize=16)
    fig.text(.5,.02,'Fixed commands within each column; 24 s trials, 4 s settling, 3 mm initial sole clearance.\nTeal = nominal model. Other bars are sensitivity tests, not validated hardware gains. × = fails direction, stability or joint-margin checks.',ha='center',fontsize=10)
    fig.tight_layout(rect=(0,.11,1,.94));fig.savefig(out/'actuator_sensitivity.png',dpi=160);plt.close(fig)
    with (out/'summary.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)


if __name__=='__main__':main()

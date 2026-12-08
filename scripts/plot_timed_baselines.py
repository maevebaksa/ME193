"""Compare frozen servo-reference hypotheses without hiding failed trials."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def render(rows,out,motions,filename):
    modes=['held_endpoint','previous_reference','measured_angle']
    labels=['Original held endpoint','Timed: previous reference','Timed: measured angle']
    colors=['#777777','#168aad','#d99132']
    display={'reserve_forward':'Earlier rejected\nforward probe','reserve_forward_grid06':'Prior qualified\n0.89 cm/s gait',
        'legacy_forward':'Original fast\nwalking gait','reserve_left':'Prior constrained\nleft turn','legacy_left':'Original fast\nleft turn',
        'reserve_right':'Prior constrained\nright turn','legacy_right':'Original fast\nright turn'}
    fig,axes=plt.subplots(len(motions),3,figsize=(16,4*len(motions)+.6),layout='constrained',squeeze=False)
    for row,motion in enumerate(motions):
        subset=[r for r in rows if r['motion']==motion]
        cases=list(dict.fromkeys(r['case'] for r in subset));x=np.arange(len(cases))
        for j,(mode,label,color) in enumerate(zip(modes,labels,colors)):
            lookup={r['case']:r for r in subset if r['reference_mode']==mode}
            for col,key in enumerate(('speed','peak_utilization','aligned_rms_deg')):
                values=[lookup[c][key] if c in lookup else np.nan for c in cases]
                shown=[min(v,10) if col==1 else v for v in values]
                bars=axes[row,col].bar(x+(j-1)*.25,shown,.24,label=label,color=color)
                for c,bar,value in zip(cases,bars,values):
                    if c in lookup and not lookup[c]['qualified']:
                        bar.set_hatch('///');bar.set_edgecolor('black')
                    if col==1 and value>10:
                        axes[row,col].text(bar.get_x()+bar.get_width()/2,10,'>10',ha='center',va='bottom',fontsize=7)
        for ax in axes[row]:
            ax.set_xticks(x,[display.get(c,c.replace('_','\n')) for c in cases],fontsize=8)
            ax.grid(axis='y',alpha=.2)
        axes[row,0].set_ylabel(motion.title()+' speed ('+subset[0]['units']+')')
        axes[row,1].set_ylabel('Peak capacity utilization (bars capped at 10)')
        axes[row,1].axhline(.8,color='red',ls='--',lw=1)
        axes[row,1].set_yscale('symlog',linthresh=1)
        axes[row,2].set_ylabel('Worst-motor aligned RMS error (degrees)')
        axes[row,2].axhline(3,color='red',ls='--',lw=1)
        axes[row,0].legend(fontsize=8)
    fig.suptitle('Matched 25 s trials at 6 V: hatched bars fail one or more gates\nReference assumptions change qualification; they are not measured firmware behavior',fontsize=14)
    fig.savefig(out/filename,dpi=150)
    plt.close(fig)


def main():
    root=Path('artifacts/cad_timed_reserve_v2')
    data=json.loads((root/'baselines/summary.json').read_text())
    if not data['complete']: raise ValueError('Baseline comparison is not complete')
    additional=json.loads((root/'grid06_baselines/summary.json').read_text())
    if not additional['complete']: raise ValueError('Corrected grid06 benchmark is not complete')
    data['rows']+=additional['rows']
    data['note']='reserve_forward is the earlier rejected speed08 probe; grid06 is the prior qualified 0.89 cm/s benchmark.'
    out=root/'figures';out.mkdir(exist_ok=True)
    render(data['rows'],out,['forward','left','right'],'reference_hypothesis_comparison.png')
    for motion in ('forward','left','right'):
        render(data['rows'],out,[motion],motion+'_reference_comparison.png')
    (out/'reference_hypothesis_comparison.json').write_text(json.dumps(data,indent=2)+'\n')


if __name__=='__main__': main()

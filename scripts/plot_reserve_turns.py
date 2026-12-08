"""Plot saved reserve-turn optimization, distinguishing feasibility from speed."""
from pathlib import Path
import argparse,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--study',required=True);args=p.parse_args();root=Path(args.study)
    warm=json.loads((root/'warm.json').read_text());manifest=json.loads((root/'manifest.json').read_text())
    fig,axes=plt.subplots(1,3,figsize=(15,4.5),layout='constrained');counts={};qualified=[]
    colors={'random':'#397ab1','cem':'#d07a21','hill':'#31966c'}
    for method in ('random','cem','hill'):
        curves=[];counts[method]={}
        for seed in manifest['seeds']:
            folder=root/f'{method}_{seed}';path=folder/'checkpoint.json'
            if not path.exists():continue
            checkpoint=json.loads(path.read_text());records=[json.loads((folder/f"proposal_{h['proposal_index']:04d}.json").read_text())for h in checkpoint['history']]
            minimum=warm['reserve']['peak_utilization'];best_score=warm['score'];yaw=warm['signed_yaw_rate_deg_s']if warm['valid']else float('nan')
            utilization=[minimum];scores=[best_score];rates=[yaw]
            for r in records:
                other={k:v for k,v in r['gates'].items()if k!='torque_reserve'}
                if all(other.values()):minimum=min(minimum,r['reserve']['peak_utilization'])
                best_score=max(best_score,r['score'])
                if r['valid']:yaw=max(yaw if np.isfinite(yaw)else -float('inf'),r['signed_yaw_rate_deg_s']);qualified.append(r)
                utilization.append(minimum);scores.append(best_score);rates.append(yaw)
            curves.append((utilization,scores,rates));counts[method][str(seed)]=dict(physics=len(records),invalid_ik=checkpoint['invalid_ik'])
            for ax,values in zip(axes,curves[-1]):ax.plot(range(len(values)),values,color=colors[method],alpha=.35,lw=1)
        if curves:
            length=min(len(v[0])for v in curves)
            for j,ax in enumerate(axes):
                a=np.array([v[j][:length]for v in curves]);mask=np.all(np.isfinite(a),axis=0)
                if not mask.any():continue
                mean=np.mean(a[:,mask],axis=0);sd=np.std(a[:,mask],axis=0,ddof=1)if len(curves)>1 else np.zeros_like(mean);x=np.arange(length)[mask]
                ax.plot(x,mean,color=colors[method],label={'random':'Random search','cem':'CEM','hill':'Hill climber'}[method])
                if len(curves)>1:ax.fill_between(x,mean-sd,mean+sd,color=colors[method],alpha=.13)
    axes[0].axhline(.8,color='red',ls='--',label='Reserve limit0.8')
    axes[0].set(title='Best utilization with other gates passing',ylabel='Peak raw-PD / available-torque ratio')
    axes[1].set(title='Best graded objective (not speed)',ylabel='Qualification / feasibility objective')
    axes[2].set(title='Best fully qualified turning speed',ylabel='Signed yaw rate (degrees/s)')
    if not qualified:axes[2].text(.5,.5,'No fully qualified optimizer trial yet',ha='center',va='center',transform=axes[2].transAxes)
    for ax in axes:
        ax.set_xlabel('Physics evaluations per seed (0 = warm)');ax.grid(alpha=.2)
        if ax.get_legend_handles_labels()[0]:ax.legend(fontsize=8)
    fig.suptitle('Smooth reserve-turn study: unchanged strict motor, tracking and actual-lift gates\nLines: individual seeds; shaded bands: sample standard deviation where both seeds have observations')
    fig.savefig(root/'learning_curves.png',dpi=170);plt.close(fig)
    (root/'plot_counts.json').write_text(json.dumps(dict(counts=counts,qualified_trials=len(qualified)),indent=2),encoding='utf-8')

if __name__=='__main__':main()

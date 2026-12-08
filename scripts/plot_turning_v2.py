"""Plot saved turning observations without rerunning or modifying a study."""
from pathlib import Path
import argparse,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study-root',default='artifacts/cad_turn_v2/studies')
    args=parser.parse_args();root=Path(args.study_root)
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained');summary={}
    for row,direction in enumerate(('left','right')):
        folder=root/(direction+'_strict');histories=[];records=[];counts={}
        for seedfolder in sorted(folder.glob('seed_*')):
            checkpoint=seedfolder/'checkpoint.json'
            if not checkpoint.exists():continue
            d=json.loads(checkpoint.read_text(encoding='utf-8'));h=d['history'];histories.append(h)
            counts[seedfolder.name]=dict(physics=len(h),invalid_ik=d['attempts']-len(h))
            axes[row,0].plot([0]+[x['physics_evaluation']for x in h],
                [json.loads((folder/'selected_warm_start.json').read_text())['signed_yaw_rate_deg_s']]+[x['best_valid_yaw_rate']for x in h],alpha=.55,label=seedfolder.name)
            for p in seedfolder.glob('proposal_*.json'):
                r=json.loads(p.read_text(encoding='utf-8'))
                if not r['invalid_ik']:records.append(r)
        if len(histories)>=2:
            n=min(map(len,histories));array=np.array([[x['best_valid_yaw_rate']for x in h[:n]]for h in histories]);x=np.arange(1,n+1)
            mean=array.mean(axis=0);sd=array.std(axis=0,ddof=1)
            axes[row,0].plot(x,mean,color='black',label='Mean of two seeds')
            axes[row,0].fill_between(x,mean-sd,mean+sd,color='black',alpha=.13,label='Sample standard deviation')
        axes[row,0].axvline(32,color='gray',ls='--',lw=1,label='CEM to hill transition')
        axes[row,0].set(title=direction.capitalize()+': best qualified yaw rate',xlabel='Physics evaluations per seed (0 = shared warm start)',ylabel='Signed yaw rate (degrees/s)')
        for valid,label,color in ((False,'Rejected by one or more gates','#aaaaaa'),(True,'Qualified 20-second trial','#007f7b')):
            selected=[r for r in records if r['valid']==valid]
            axes[row,1].scatter([r['max_com_excursion_m']*100 for r in selected],[r['signed_yaw_rate_deg_s']for r in selected],s=18,color=color,alpha=.7,label=label)
        axes[row,1].axvline(6,color='red',ls='--',lw=1,label='6 cm excursion gate')
        axes[row,1].set(title=direction.capitalize()+': all optimizer physics trials',xlabel='Maximum COM excursion (cm)',ylabel='Signed yaw rate (degrees/s)')
        summary[direction]=dict(counts=counts,qualified=sum(r['valid']for r in records),physics=len(records),
            uncertainty='Sample standard deviation of two independent seeds, only at evaluations completed by both; shared warm start excluded from optimizer budget.')
    for ax in axes.flat:ax.grid(alpha=.2);ax.legend(fontsize=7)
    fig.suptitle('V5 mass model, 50 Hz control, unchanged 6 V motor envelope\nCEM followed by hill climbing; short-trial qualification is not long-run certification')
    fig.savefig(root/'learning_curves.png',dpi=170);plt.close(fig)
    (root/'plot_counts.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')

if __name__=='__main__':main()

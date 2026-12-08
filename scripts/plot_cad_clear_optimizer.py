"""Separate shared warm-start performance from newly evaluated optimizer proposals."""
from pathlib import Path
import json,argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--limit',type=int);args=parser.parse_args();prefix=f'first{args.limit}_'if args.limit else ''
 out=Path('artifacts/cad_lift_search/cad_filtered_optimizer');methods=('random','hillclimb','cem');counts={};allrecords=[]
 fig,axes=plt.subplots(1,2,figsize=(12,4.8))
 for method in methods:
  new_histories=[];warm_histories=[]
  for seed in (0,1,2):
   folder=out/f'{method}_{seed}';path=folder/'checkpoint.json'
   if not path.exists():continue
   state=json.loads(path.read_text());best=0.;h=[]
   indices=state['trial_proposals'][:args.limit]if args.limit else state['trial_proposals']
   for index in indices:
    record=json.loads((folder/f'proposal_{index:04d}.json').read_text());allrecords.append(record)
    if record['qualified']:best=max(best,record['metrics']['speed_cm_s'])
    h.append(best)
   new_histories.append(h);warm_histories.append(np.array(state['history'])*100)
   counts[folder.name]=dict(physics_evaluations=len(indices),invalid_ik=(indices[-1]+1-len(indices))if indices else 0,best_new_qualified_cm_s=best)
  if len(new_histories)!=3:continue
  for ax,arrays,start in ((axes[0],warm_histories,0),(axes[1],new_histories,1)):
   n=min(map(len,arrays));n=min(n,args.limit+(1 if start==0 else 0))if args.limit else n;a=np.array([v[:n]for v in arrays]);x=np.arange(start,n+start)
   ax.errorbar(x,a.mean(axis=0),yerr=a.std(axis=0),capsize=2,label={'random':'Random search','hillclimb':'Hill climber','cem':'Cross-entropy (CEM)'}[method])
 axes[0].set_title('Incumbent including common screen winner\nEvaluation 0 = shared warm start; vertical axis zoomed')
 axes[1].set_title('Best newly evaluated qualifying proposal only')
 for ax in axes:
  ax.set(xlabel='Optimizer evaluations (shared warm start excluded)',ylabel='Qualified COM speed (cm/s)');ax.grid(alpha=.25);ax.legend()
 fig.suptitle('Equal-budget search: mean '+chr(177)+' population SD across three seeds');fig.tight_layout();fig.savefig(out/(prefix+'exploratory_learning_curves.png'),dpi=170);plt.close(fig)
 (out/(prefix+'optimizer_evaluation_counts.json')).write_text(json.dumps(counts,indent=2)+'\n',encoding='utf-8')
 if not allrecords:return
 fig,ax=plt.subplots(figsize=(8,5))
 for valid,marker,label in ((False,'x','Failed simulation gates'),(True,'o','Passed lift and motion gates')):
  rows=[r for r in allrecords if r['qualified']==valid]
  if not rows:continue
  scatter=ax.scatter([r['parameters']['stroke_m']*100 for r in rows],[r['parameters']['frequency_hz']for r in rows],c=[r['metrics']['speed_cm_s']for r in rows],cmap='viridis',vmin=0,vmax=max(r['metrics']['speed_cm_s']for r in allrecords),marker=marker,label=label,alpha=.8)
 fig.colorbar(scatter,ax=ax,label='Measured COM speed (cm/s)');ax.set(xlabel='Requested ankle-pin stroke (cm)',ylabel='Requested gait frequency (Hz)',title='Optimizer proposals under the same 6 V actuator model');ax.legend();ax.grid(alpha=.2);fig.tight_layout();fig.savefig(out/(prefix+'stride_frequency_search.png'),dpi=170);plt.close(fig)

if __name__=='__main__':main()

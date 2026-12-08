"""Rebuild auditable timed-search counts and two-seed learning curves."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
 p=argparse.ArgumentParser();p.add_argument('--root',default='artifacts/cad_timed_reserve_v2/formal');a=p.parse_args();root=Path(a.root);allcounts={}
 for motion in ('forward','left','right'):
  out=root/motion
  if not(out/'manifest.json').exists():continue
  m=json.loads((out/'manifest.json').read_text());runs={}
  for path in sorted(out.glob('*/checkpoint.json')):runs[path.parent.name]=json.loads(path.read_text())
  counts=dict(motion=motion,planned_optimizer_physics=len(m['methods'])*len(m['seeds'])*m['budget_per_method_seed'],completed_optimizer_physics=sum(len(r['history'])for r in runs.values()),optimizer_invalid_ik=sum(r['attempts']-len(r['history'])for r in runs.values()),screen_physics=0,screen_invalid_ik=0,runs={})
  for path in(out/'screens').glob('candidate_*.json'):
   r=json.loads(path.read_text());counts['screen_invalid_ik'if r['invalid_ik']else'screen_physics']+=1
  fig,ax=plt.subplots(figsize=(8,4.7));colors={'random':'#2967b0','hill':'#db6c21'}
  for method in m['methods']:
   arrays=[]
   for seed in m['seeds']:
    key=f'{method}_{seed}';r=runs.get(key);history=[]if r is None else r['history']
    counts['runs'][key]=dict(physics=len(history),invalid_ik=0 if r is None else r['attempts']-len(history),qualified_proposals=sum(h['valid']for h in history))
    arrays.append([h['best_qualified_speed'] if h['best_qualified_speed']is not None else 0 for h in history])
   n=min(map(len,arrays))
   if not n:continue
   data=np.array([x[:n]for x in arrays]);mean=data.mean(axis=0);sd=data.std(axis=0,ddof=1)if len(data)>1 else np.zeros(n);x=np.arange(1,n+1)
   ax.plot(x,mean,label={'random':'Random search','hill':'Hill climber'}[method],color=colors[method]);ax.fill_between(x,mean-sd,mean+sd,color=colors[method],alpha=.18)
  ax.set(xlabel='Optimizer physics evaluations (shared screens excluded)',ylabel='Best qualified '+('forward speed (cm/s)'if motion=='forward'else'yaw rate (degrees/s)'),title=motion.title()+' — timed-reference hypothesis\nMean ± sample SD across two independent seeds')
  if ax.lines:ax.legend()
  ax.grid(alpha=.2);fig.text(.02,.015,'Zero means no qualified gait yet. Shared warm start included in incumbent; only matched seed counts plotted.',fontsize=8)
  fig.tight_layout(rect=(0,.05,1,1));fig.savefig(out/'learning_curves.png',dpi=170);plt.close(fig)
  counts['complete']=counts['completed_optimizer_physics']==counts['planned_optimizer_physics'];(out/'evaluation_counts.json').write_text(json.dumps(counts,indent=2)+'\n',encoding='utf-8');allcounts[motion]=counts
 (root/'evaluation_counts.json').write_text(json.dumps(allcounts,indent=2)+'\n',encoding='utf-8')
if __name__=='__main__':main()

"""Plot feasible speed histories; rejected stop-exploiting trials never count."""
from pathlib import Path
import json,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=Path('artifacts/cad_quadruped_bracket');fig,axes=plt.subplots(1,3,figsize=(14,4),sharey=True);histories={}
for ax,method in zip(axes,('random','hillclimb','cem')):
 series=[]
 for seed in (0,1,2):
  best=0.;history=[]
  for i in range(8):
   r=json.loads((out/f'optimization/{method}_{seed}_{i:02d}.json').read_text())
   if r.get('qualified'):best=max(best,r['metrics']['phase_aligned_base_speed_m_s']*100)
   history.append(best)
  series.append(history)
 histories[method]=series;a=np.array(series);x=np.arange(1,9);mean=a.mean(0);sd=a.std(0);ax.plot(x,mean);ax.fill_between(x,mean-sd,mean+sd,alpha=.2);ax.set(title=method,xlabel='Evaluation');ax.grid(alpha=.2)
axes[0].set_ylabel('Best short-trial qualified base speed (cm/s)\nMean +/- SD across3seeds');fig.text(.5,.005,'Qualified includes direction, active joint margin, upright body and no inverted feet. Zero means no qualifying candidate yet.',ha='center',fontsize=9);fig.tight_layout(rect=[0,.035,1,1]);fig.savefig(out/'learning_curves.png',dpi=170);plt.close(fig)
(out/'qualified_learning_histories.json').write_text(json.dumps(dict(unit='cm/s',zero_convention='no qualifying candidate yet',histories=histories),indent=2),encoding='utf8')

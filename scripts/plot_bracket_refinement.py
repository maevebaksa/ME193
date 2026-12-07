"""Keep trajectory changes separate from matched controller-cap comparisons."""
from pathlib import Path
import json,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=Path('artifacts/cad_quadruped_bracket');slew=Path('artifacts/cad_bracket_slew_search');fig,axes=plt.subplots(1,2,figsize=(11,4.5),sharey=True)
a=[json.loads((slew/f'paired_{c}.json').read_text())for c in (1.,1.5,2.)];axes[0].plot([r['cap_rad_s']for r in a],[r['metrics']['speed_cm_s']for r in a],'o-');axes[0].set_title('Same initial trajectory:18-second trials')
u=json.loads((slew/'upper_cap/summary.json').read_text())['trials'];base=json.loads((slew/'local_06.json').read_text());axes[1].plot([2.,2.5,3.],[base['metrics']['speed_cm_s']]+[r['metrics']['speed_cm_s']for r in u],'o-',label='18-second screen');longbase=json.loads((slew/'candidate_2_60s/metrics.json').read_text());axes[1].plot([2.,2.5,3.],[longbase['speed_cm_s']]+[r['checks']['60']['speed_cm_s']for r in u],'s--',label='60-second verification');axes[1].set_title('Same timing-refined trajectory');axes[1].legend()
for ax in axes:ax.set(xlabel='Target slew ceiling (rad/s)',ylabel='Whole-robot COM speed (cm/s)');ax.grid(alpha=.2)
fig.text(.5,.01,'Physical6Vtorque-speed envelope unchanged. Different trajectories between panels; do not join them into one cap-only curve.',ha='center',fontsize=9);fig.tight_layout(rect=[0,.04,1,1]);fig.savefig(out/'target_slew_comparison.png',dpi=170);plt.close(fig)
fig,ax=plt.subplots(figsize=(9,4.5));best=0.;history=[];accepted=[];rejected=[]
for i in range(24):
 r=json.loads((out/f'refinement/trial_{i:02d}.json').read_text())
 if not r['invalid']:
  value=r['metrics']['phase_aligned_base_speed_m_s']*100
  if r['qualified']:best=max(best,value);accepted.append((i+1,value))
  else:rejected.append((i+1,value))
 history.append(best)
if accepted:ax.scatter(*zip(*accepted),label='Qualified short trial',s=18)
if rejected:ax.scatter(*zip(*rejected),marker='x',color='red',label='Rejected: direction or active margin',s=28)
ax.plot(range(1,25),history,label='Best qualified local trial');ax.set(xlabel='Local evaluation',ylabel='Cycle-aligned base speed (cm/s)',title='Separate24-trial refinement at1rad/s target slew');ax.legend(fontsize=8);ax.grid(alpha=.2);fig.tight_layout();fig.savefig(out/'local_refinement_curve.png',dpi=170);plt.close(fig)
fig,ax=plt.subplots(figsize=(10,4.5));records=[json.loads((out/f'refinement/screen_{i:02d}.json').read_text())for i in range(12)];values=[r.get('metrics',{}).get('speed_cm_s',np.nan)for r in records];ax.bar(range(1,13),values,color=['#bb7359']*6+['#759fbd']*4+['#299b8f']*2);ax.axhline(0,color='black',lw=.7);ax.set(xticks=range(1,13),xlabel='Case (1-6 compact trot;7-10 high-lift crawl;11-12 extended-knee fast crawl)',ylabel='18-second COM speed (cm/s)',title='Mechanically different posture and pattern trials');ax.grid(axis='y',alpha=.2);fig.tight_layout();fig.savefig(out/'pattern_posture_comparison.png',dpi=170)

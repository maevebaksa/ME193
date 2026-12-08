"""Plot saved reserve-forward histories without changing optimizer observations."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--study',default='artifacts/cad_motor_reserve_v1/forward/formal_v1');args=parser.parse_args()
 out=Path(args.study);manifest=json.loads((out/'manifest.json').read_text());warm=json.loads((out/'selected_warm_start.json').read_text());runs={}
 for method in manifest['methods']:
  for seed in manifest['seeds']:
   p=out/f'{method}_{seed}'/'checkpoint.json'
   if p.exists():runs[f'{method}_{seed}']=json.loads(p.read_text())
 fig,axes=plt.subplots(1,2,figsize=(13,5),layout='constrained')
 for method in manifest['methods']:
  available=[runs[f'{method}_{seed}'] for seed in manifest['seeds'] if f'{method}_{seed}' in runs]
  if len(available)!=len(manifest['seeds']):continue
  n=min(len(r['history']) for r in available)
  for ax,field,start,scale in [(axes[0],'best_score',warm['score'],1),(axes[1],'best_qualified_speed_m_s',warm['metrics']['speed_m_s'] if warm['valid'] else 0,100)]:
   a=np.asarray([[start]+[(h[field] if h[field] is not None else 0) for h in r['history'][:n]] for r in available])*scale
   mean=a.mean(axis=0);sd=a.std(axis=0,ddof=1) if len(a)>1 else np.zeros(len(mean));x=np.arange(len(mean))
   ax.plot(x,mean,label=method);ax.fill_between(x,mean-sd,mean+sd,alpha=.18)
 for ax in axes:ax.set_xlabel('Physics evaluations per run (0 = common warm anchor)');ax.grid(alpha=.2);ax.legend()
 axes[0].set_title('Constraint feasibility / qualified objective');axes[0].set_ylabel('Best score; qualified scores ≥100')
 axes[1].set_title('Best fully search-qualified forward speed');axes[1].set_ylabel('COM speed (cm/s); zero = no qualifying candidate yet')
 fig.suptitle('Forward reserve study: mean ± sample SD, two seeds; screens excluded')
 fig.savefig(out/'learning_curves.png',dpi=160);plt.close(fig)
 (out/'plot_counts.json').write_text(json.dumps({'counts':{n:len(r['history']) for n,r in runs.items()},'band':'sample SD across two seeds at common completed indices','zero_speed_means':'no search-qualified candidate, not measured stationary gait','body_tilt_gate':'Included explicitly in search and final verification' if manifest.get('protocol_revision',1)>=2 else '60s verification must also have maximum body tilt≤10deg; formal_v1 search lacks that explicit gate'},indent=2)+'\n')

if __name__=='__main__':main()

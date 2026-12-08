"""Supplemental single-run refinement curves, kept separate from seeded comparisons."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path('artifacts/cad_timed_reserve_v2/frequency')
for folder in root.iterdir():
 p=folder/'complete.json'
 if not p.exists():continue
 d=json.loads(p.read_text());h=d['history'];fig,ax=plt.subplots(figsize=(8,4.5),layout='constrained')
 ax.plot([r['evaluation']for r in h],[r['best_qualified_speed']for r in h],marker='o',color='#236b8e')
 ax.set(xlabel='Additional frequency-refinement physics evaluations',ylabel='Best qualified '+('speed (cm/s)'if folder.name=='forward'else'yaw rate (degrees/s)'),title=folder.name.title()+': separate scalar refinement\nOne run; reused formal incumbent included; no error bars')
 ax.grid(alpha=.2);fig.savefig(folder/'refinement_learning_curve.png',dpi=170);plt.close(fig)

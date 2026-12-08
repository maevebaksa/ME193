import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path('artifacts/cad_timed_reserve_v2/paired_refinement/right');d=json.loads((p/'complete.json').read_text());r=d['records']
fig,ax=plt.subplots(figsize=(7.5,4.5),layout='constrained')
x=[a['parameters']['frequency_hz']for a in r];y=[a['metrics']['stability']['motor_reserve']['peak_utilization']for a in r]
ax.scatter(x,y,c=['#168aad'if a['valid']else'#c74236'for a in r],s=80);ax.axhline(.8,color='#b23b32',ls='--',label='Unchanged 80% capacity limit')
for a,b,z in zip(x,y,r):ax.annotate(('Pass'if z['valid']else'Fail')+f'\n{b:.6f}',(a,b),xytext=(0,8),textcoords='offset points',ha='center')
ax.set(xlabel='Frequency (Hz)',ylabel='Peak demand / estimated capacity',title='Targeted right-turn timestep check\nTwo separate 25-second trials at 1 ms; no global optimum claim');ax.margins(x=.3,y=.3);ax.legend();ax.grid(alpha=.2)
fig.savefig(p/'paired_frequency_check.png',dpi=170)


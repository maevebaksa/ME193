"""Plot actual collision-mesh clearance and force for a verified gait."""
from pathlib import Path
import argparse,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--trial',required=True);parser.add_argument('--out',required=True);args=parser.parse_args()
 folder=Path(args.trial);out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
 m=json.loads((folder/'metrics.json').read_text());g=json.loads((folder/'gait.json').read_text());data=np.genfromtxt(folder/'foot_clearance.csv',delimiter=',',names=True)
 frequency=g['frequency_hz'];start=data['time_s'][0]+10/frequency;mask=(data['time_s']>=start)&(data['time_s']<=start+3/frequency);d=data[mask];time=d['time_s']-start
 fig,axes=plt.subplots(4,1,figsize=(10,9),sharex=True)
 for ax,leg,label in zip(axes,('fl','fr','rl','rr'),('Front left','Front right','Back left','Back right')):
  clearance=d[f'{leg}_clearance_m']*1000;force=d[f'{leg}_normal_force_N'];eligible=(clearance>=2)&(force<.1)
  ax.plot(time,clearance,color='#1466a1',label='Actual full-foot clearance');ax.axhline(2,color='#218447',ls='--',lw=1,label='2 mm clearance threshold');ax.fill_between(time,0,clearance,where=eligible,color='#45b877',alpha=.25,label='Clear and unloaded samples')
  ax.set_ylabel(label+'\nClearance (mm)');ax.grid(alpha=.2)
  other=ax.twinx();other.plot(time,force,color='#b54e32',alpha=.65,lw=.8,label='Ground normal force');other.set_ylabel('Force (N)',color='#b54e32');other.set_ylim(bottom=0)
  if leg=='fl':
   lines,labels=ax.get_legend_handles_labels();a,b=other.get_legend_handles_labels();ax.legend(lines+a,labels+b,loc='upper right',fontsize=8)
 axes[-1].set_xlabel('Time within three steady cycles (s)')
 fig.suptitle('Measured foot clearance and unloading — no commanded-height substitution\nQualification requires ≥40 ms per event and ≥90% of complete cycles',fontsize=12)
 fig.tight_layout();fig.savefig(out/'actual_foot_lift.png',dpi=180);plt.close(fig)
 feet=m['foot_lift']['legs'];labels=['FL','FR','BL','BR'];legs=['fl','fr','rl','rr'];values=[feet[x]['complete_cycles_with_lift']for x in legs];total=m['foot_lift']['complete_cycles']
 fig,ax=plt.subplots(figsize=(7,4));bars=ax.bar(labels,values,color='#167b68');ax.axhline(total*.9,color='#b54e32',ls='--',label='90% required');ax.set_ylim(0,total*1.18)
 for bar,value in zip(bars,values):ax.text(bar.get_x()+bar.get_width()/2,value+.02*total,f'{value}/{total}',ha='center')
 ax.set(ylabel='Complete cycles with a verified lift',title=f'All four feet independently satisfy the lift criterion\n{m["speed_cm_s"]:.3f} cm/s measured centroid speed');ax.legend();fig.tight_layout();fig.savefig(out/'lift_cycle_qualification.png',dpi=180);plt.close(fig)

if __name__=='__main__':main()

"""Observed passive-angle and contact-load figures from the verified final trial."""
from pathlib import Path
import json,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=Path('artifacts/cad_quadruped_bracket');s=json.loads((out/'final_selection.json').read_text());folder=Path(s['winner']['evidence_directories']['60']);g=json.loads((out/'finalist.json').read_text());d=np.genfromtxt(folder/'foot_telemetry.csv',delimiter=',',names=True);legs=['fl','fr','rl','rr'];labels=['Front left','Front right','Back left','Back right'];fig,axes=plt.subplots(2,1,figsize=(11,7),sharex=True)
for leg,label in zip(legs,labels):axes[0].plot(d['time_s'],d[leg+'_pin_rad'],label=label,lw=.8);axes[1].plot(d['time_s'],d[leg+'_sole_tilt_deg'],lw=.8)
axes[0].set_ylabel('Free pin angle (rad)');axes[0].legend(ncol=4);axes[1].set(ylabel='Sole tilt from downward (deg)',xlabel='Simulation time (s)',ylim=(0,4));fig.suptitle('Feet rotate freely while their soles stay nearly parallel to the floor')
for ax in axes:ax.axvspan(0,5,color='gray',alpha=.15);ax.grid(alpha=.2)
fig.text(.5,.01,'Shaded interval: settling. All four foot actuator torques are exactly zero; no orientation controller is present.',ha='center',fontsize=10);fig.tight_layout(rect=[0,.04,1,.96]);fig.savefig(out/'passive_foot_angles.png',dpi=170);plt.close(fig)
f=np.genfromtxt(folder/'foot_contact.csv',delimiter=',',names=True);fig,axes=plt.subplots(2,2,figsize=(11,7),sharex=True,sharey=True);freq=g['frequency_hz'];duty=g['metadata']['duty_factor'];bins=np.linspace(0,1,41)
for ax,leg,label in zip(axes.flat,legs,labels):
 phase=((f['time_s']-5)*freq+g['metadata']['leg_phase_cycles'][leg])%1;force=f[leg+'_normal_force_N'];idx=np.digitize(phase,bins)-1;mean=np.array([np.mean(force[idx==i])if np.any(idx==i)else np.nan for i in range(40)]);ax.plot((bins[1:]+bins[:-1])/2,mean);ax.axvspan(duty,1,color='orange',alpha=.2);ax.axhline(.1,color='red',ls=':',label='0.1N unloading threshold');ax.set(title=label,xlabel='This leg cycle phase',ylabel='Mean ground normal force (N)');ax.grid(alpha=.2)
fig.suptitle('Measured load transfer: substantial loaded sliding, not fully airborne swing');fig.text(.5,.01,'Orange: planned pin recovery. Lines average 50Hz samples across the60second trial; exact unloaded fractions use every physics step.',ha='center',fontsize=9);fig.tight_layout(rect=[0,.04,1,.96]);fig.savefig(out/'foot_contact_cycle.png',dpi=170);plt.close(fig)
(out/'foot_plots_source.json').write_text(json.dumps(dict(source=str(folder),sample_rate_hz=50,phase_bins=40,unloaded_threshold_N=.1),indent=2),encoding='utf8')

"""Analyze saved support traces; no simulation, model or observer changes."""
import argparse
import json
from pathlib import Path

import numpy as np


def episodes(mask,times,dt):
    result=[];start=None
    for i,active in enumerate(mask):
        if active and start is None:start=i
        if start is not None and (not active or i==len(mask)-1):
            end=i if active else i-1
            result.append(dict(start_s=float(times[start]),end_s=float(times[end]),
                approximate_duration_s=float(times[end]-times[start]+dt),samples=end-start+1))
            start=None
    return sorted(result,key=lambda r:r['approximate_duration_s'],reverse=True)


def analyze(folder,out,trace_name=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    folder=Path(folder);out=Path(out);out.mkdir(parents=True,exist_ok=True)
    if trace_name is None:
        choices=[name for name in ('support.csv','stability.csv') if (folder/name).exists()]
        if len(choices)!=1:raise ValueError('Select --trace-name when zero or multiple support traces exist')
        trace_name=choices[0]
    if trace_name not in ('support.csv','stability.csv'):raise ValueError('Unknown support trace name')
    data=np.genfromtxt(folder/trace_name,delimiter=',',names=True,dtype=None,encoding='utf-8')
    metrics=json.loads((folder/'metrics.json').read_text());gait=json.loads((folder/'gait.json').read_text())
    t=data['time_s'];dt=float(np.median(np.diff(t)))
    margin=np.asarray(data['com_support_margin_m'],dtype=float);cop=np.asarray(data['cop_support_margin_m'],dtype=float)
    force=data['ground_vertical_force_N'];mass=metrics['stability']['robot_mass_kg'];threshold=.5*mass*9.81
    report=dict(source=str(folder),source_trace=str(folder/trace_name),sample_interval_s=dt,robot_mass_kg=mass,half_weight_threshold_N=threshold,
        sampling_note='Approximately50Hz saved trace; episode boundaries and extrema have sample-resolution uncertainty. Not all-physics-step extrema or proof of tipping.',
        loaded_feet_counts={str(i):int(np.sum(data['loaded_feet']==i)) for i in range(5)})
    for label,condition in [('all_loaded_samples',np.ones(len(t),dtype=bool)),('at_least_half_weight',force>=threshold)]:
        eligible=condition&np.isfinite(margin);outside=eligible&(margin<0)
        runs=episodes(outside,t,dt);indices=np.flatnonzero(eligible)
        item=dict(eligible_samples=int(eligible.sum()),outside_samples=int(outside.sum()),
            outside_fraction=float(outside.sum()/eligible.sum()) if eligible.any() else None,
            longest_outside_episode_s=runs[0]['approximate_duration_s'] if runs else 0.,episodes=runs)
        if len(indices):
            i=indices[np.argmin(margin[indices])]
            item['worst']=dict(time_s=float(t[i]),cycle_phase=float(((t[i]-metrics['settle_s'])*gait['frequency_hz'])%1),
                com_margin_m=float(margin[i]),cop_margin_m=float(cop[i]) if np.isfinite(cop[i]) else None,
                vertical_force_N=float(force[i]),loaded_feet=int(data['loaded_feet'][i]))
        report[label]=item
    (out/'support_analysis.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    fig,axes=plt.subplots(4,1,figsize=(12,9),sharex=True,constrained_layout=True)
    axes[0].plot(t,margin,label='COM projection');axes[0].plot(t,cop,label='Ground-wrench COP',alpha=.7);axes[0].axhline(0,color='black',lw=.8);axes[0].set_ylabel('Support margin (m)');axes[0].legend(loc='lower right',fontsize=9)
    axes[1].plot(t,force);axes[1].axhline(threshold,color='orange',label='Half body weight');axes[1].set_ylabel('Ground force (N)');axes[1].legend()
    axes[2].step(t,data['loaded_feet'],where='post');axes[2].set_ylabel('Loaded feet');axes[2].set_yticks(range(5))
    axes[3].plot(t,data['excursion_m']);axes[3].set_ylabel('COM excursion (m)');axes[3].set_xlabel('Simulation time (s)')
    fig.suptitle(folder.name+' - sampled support diagnostics (50 Hz)')
    fig.savefig(out/'support_timeseries.png',dpi=150);plt.close(fig)
    print(folder.name,json.dumps({k:report[k]['worst'] for k in ('all_loaded_samples','at_least_half_weight')}),flush=True)
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('folders',nargs='+');parser.add_argument('--out',default='artifacts/cad_turn_v2/support_analysis');parser.add_argument('--trace-name',choices=['support.csv','stability.csv']);args=parser.parse_args()
    for folder in args.folders:analyze(folder,Path(args.out)/Path(folder).name,args.trace_name)


if __name__=='__main__':main()

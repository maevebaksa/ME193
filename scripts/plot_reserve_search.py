"""Plot recorded feasible/infeasible observations; never fill missing winners."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',default='artifacts/cad_motor_reserve_v1')
    parser.add_argument('--out',default='artifacts/cad_motor_reserve_v1/figures')
    args=parser.parse_args();root=Path(args.root);out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    observations=[]
    for p in sorted(root.rglob('*.json')):
        if 'sources' in p.parts or 'prefreeze_aborted' in p.parts or any('static' in part for part in p.parts):continue
        if p.stem.startswith(('selected_','best','checkpoint','complete','summary')):continue
        d=json.loads(p.read_text(encoding='utf-8'))
        if not isinstance(d,dict) or not {'parameters','metrics','gait'}<=d.keys():continue
        m=d['metrics'];r=m.get('stability',{}).get('motor_reserve')
        if not r:continue
        kind=('left' if any(part.startswith('left') for part in p.parts) else 'right') if 'turns' in p.parts else 'forward'
        observations.append(dict(source=p.as_posix(),kind=kind,valid=bool(d.get('valid',False)),
            utilization=r['peak_utilization'],rms=r['rms_tracking_deg'],peak=r['peak_tracking_deg'],
            speed=m['speed_cm_s'] if kind=='forward' else (1 if kind=='left' else -1)*m['unwrapped_heading_change_deg']/m['measured_interval_s']))
    fig,axes=plt.subplots(1,3,figsize=(15,4.8),layout='constrained')
    for ax,kind in zip(axes,('forward','left','right')):
        rows=[r for r in observations if r['kind']==kind]
        for valid,color,label in ((False,'#8b8b8b','Fails at least one gate'),(True,'#237c52','Passes every gate')):
            subset=[r for r in rows if r['valid']==valid]
            ax.scatter([r['speed'] for r in subset],[r['utilization'] for r in subset],c=color,s=22,alpha=.7,label=label)
        ax.axhline(.8,color='#b13e42',ls='--',label='Maximum allowed utilization')
        ax.set(title=kind.title(),xlabel='COM speed (cm/s)' if kind=='forward' else 'Signed turn rate (degrees/s)',ylabel='Peak unclipped PD / estimated capacity')
        if rows and max(r['utilization'] for r in rows)>10:ax.set_yscale('symlog',linthresh=1)
        ax.grid(alpha=.2)
    axes[0].legend(fontsize=7)
    fig.suptitle('6 V constrained search: a low torque ratio alone is not a qualified gait')
    fig.savefig(out/'speed_vs_torque_reserve.png',dpi=180);plt.close(fig)
    fig,ax=plt.subplots(figsize=(8,5),layout='constrained')
    for kind,color in (('forward','#34699a'),('left','#a76a25'),('right','#6e4e9c')):
        rows=[r for r in observations if r['kind']==kind]
        ax.scatter([r['rms'] for r in rows],[r['peak'] for r in rows],s=22,c=color,label=kind,alpha=.6)
    ax.axvline(3,color='#b13e42',ls='--');ax.axhline(6,color='#b13e42',ls='--')
    ax.set(xlabel='Worst motor RMS tracking error (degrees)',ylabel='Worst motor peak tracking error (degrees)',title='Tracking limits: RMS ≤ 3°, peak ≤ 6°')
    ax.legend();ax.grid(alpha=.2);fig.savefig(out/'tracking_constraints.png',dpi=180);plt.close(fig)
    (out/'observations.json').write_text(json.dumps(observations,indent=2)+'\n')
    print(json.dumps({'observations':len(observations),'qualified':sum(r['valid'] for r in observations)}))


if __name__=='__main__':main()

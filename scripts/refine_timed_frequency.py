"""Separate bounded frequency refinement; does not assume global feasibility is monotonic."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'): os.environ[key]='1'
import argparse
import hashlib
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.optimize_timed_gaits import assess,make_gait,make_turn,write
from me193.sim.timed_runner import run_trial
from me193.sim.timed_reference import TimedReserveObserver


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--motion',choices=['forward','left','right'],required=True)
    p.add_argument('--formal',required=True);p.add_argument('--out',required=True)
    p.add_argument('--budget',type=int,default=8);p.add_argument('--upper-hz',type=float,default=.85)
    a=p.parse_args();formal=Path(a.formal);out=Path(a.out)
    complete=json.loads((formal/'complete.json').read_text());warm=complete['best']
    if not warm['valid'] or warm['metrics'].get('timed_command_hypothesis')!='previous_reference':
        raise ValueError('Need a qualified timed formal seed')
    low=float(warm['parameters']['frequency_hz']);high=a.upper_hz
    if not 0<low<high<=1.2 or not 2<=a.budget<=20: raise ValueError('Invalid bounded search')
    model=ROOT/'models/cad_mass_v5/robot.xml';profile=json.loads(model.with_name('profile.json').read_text())
    sources=[Path(__file__).resolve(),formal/'complete.json',formal/'manifest.json',ROOT/'scripts/optimize_timed_gaits.py',ROOT/'me193/sim/timed_runner.py',ROOT/'me193/sim/timed_reference.py',model,model.with_name('profile.json')]
    hashes={str(x):hashlib.sha256(x.read_bytes()).hexdigest() for x in sources}
    manifest=dict(motion=a.motion,budget=a.budget,lower_hz=low,upper_hz=high,reference_mode='previous_reference',duration_s=25,settle_s=5,
        method='Bounded scalar frequency refinement: probe upper bound then bisect passing/failing bracket. Retain fastest qualified observed result; no global monotonicity/optimality claim.',
        inherited_physics_and_gates_manifest=str(formal/'manifest.json'),source_hashes=hashes,warm_reused_excluded_from_budget=True)
    if (out/'manifest.json').exists() and json.loads((out/'manifest.json').read_text())!=manifest:
        raise ValueError('Frozen inputs changed')
    write(out/'manifest.json',manifest);best=warm;history=[]
    for i in range(a.budget):
        frequency=high if i==0 else (low+high)/2
        params=dict(warm['parameters'],frequency_hz=frequency)
        dest=out/f'proposal_{i:02d}.json'
        if dest.exists():
            r=json.loads(dest.read_text())
            if r['parameters']!=params: raise ValueError('Resume parameters disagree')
        else:
            gait=make_gait(profile,params) if a.motion=='forward' else make_turn(profile,params,a.motion)
            metrics=run_trial(gait,model,duration=25,settle=5,control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,
                reference_mode='previous_reference',observer=TimedReserveObserver(settle_s=5,control_interval_s=.02))
            r=dict(parameters=params,gait=gait,metrics=metrics,invalid_ik=False,source=str(dest),**assess(metrics,a.motion))
            write(dest,r)
        if r['valid']:
            low=frequency
            if r['score']>best['score']: best=r
        else: high=frequency
        history.append(dict(evaluation=i+1,frequency_hz=frequency,qualified=r['valid'],speed=r['speed'],
            failed_gates=[k for k,v in r['gates'].items() if not v],best_qualified_speed=best['speed']))
        write(out/'progress.json',dict(history=history,best=best))
        print(a.motion,i+1,frequency,r['valid'],r['speed'],flush=True)
        if low==high: break  # The declared upper bound passed; no duplicate evaluations.
    if hashes!={str(x):hashlib.sha256(x.read_bytes()).hexdigest() for x in sources}: raise ValueError('Sources changed')
    write(out/'complete.json',dict(complete=True,physics_evaluations=len(history),warm_reused=True,history=history,best=best,
        termination='upper_bound_passed' if low==high else 'declared_budget_complete'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(8,4.5),layout='constrained')
    for passed,color in ((True,'#168aad'),(False,'#d04b36')):
        data=[r for r in history if r['qualified']==passed]
        ax.scatter([r['frequency_hz'] for r in data],[r['speed'] for r in data],c=color,label='Qualified' if passed else 'Failed constraints')
    ax.scatter([warm['parameters']['frequency_hz']],[warm['speed']],marker='*',s=120,c='black',label='Reused starting gait')
    ax.set(xlabel='Frequency (Hz)',ylabel='Speed (cm/s)' if a.motion=='forward' else 'Turn rate (degrees/s)',title=a.motion.title()+': separate frequency refinement (25 s trials)')
    ax.legend();ax.grid(alpha=.2);fig.savefig(out/'frequency_refinement.png',dpi=150);plt.close(fig)


if __name__=='__main__': main()

"""Finite bare-shank gait optimization and matched hinged-foot comparisons.

No robot connection or deployed gait changes. Effective gait frequency is explicit;
search uses playback scale 1. Qualification gates never relax if none pass.
"""
import os
os.environ.setdefault('OMP_NUM_THREADS','1')
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import argparse
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
import random
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
from scripts.optimize_foot_catch import make_gait,write

BOUNDS=dict(stroke=(.02,.07),lift=(.01,.03),down=(.205,.235),center=(.02,.07),
            duty=(.80,.88),frequency=(.05,.35),shift=(0.,.04))
GATES=dict(torque_utilization_max=.85,tracking_deg_max=10.,body_tilt_deg_max=15.,
           absolute_roll_deg_max=5.,absolute_rl_swing_roll_deg_max=5.,
           drift_m_max=.04,stop_overtravel_deg_max=.1,min_speed_m_s=.0001,
           unintended_ground_contact_time_s_max=.02,self_collision_time_s_max=.02)


def assess(m):
    roll=max(abs(m['roll_min_deg']),abs(m['roll_max_deg']))
    rl=max(abs(m['rl_swing_roll_min_deg']),abs(m['rl_swing_roll_max_deg']))
    over=m.get('hard_stop',{}).get('max_overtravel_deg',0.)
    checks=dict(no_fall=not m['fallen'],torque=m['torque_utilization_peak']<.85,
        tracking=m['tracking_peak_deg']<10,tilt=m['body_tilt_peak_deg']<15,
        roll=roll<5,rl_roll=rl<5,drift=abs(m.get('signed_drift_m',m['drift_m']))<.04,
        stop=over<=.1,forward=m['speed_m_s']>.0001,
        ground=m.get('unintended_ground_contact_time_s',0)<=.02,self_collision=m.get('self_collision_time_s',0)<=.02)
    good=all(checks.values())
    penalty=(5*bool(m['fallen'])+max(0,m['torque_utilization_peak']/.85-1)*5+
        max(0,m['tracking_peak_deg']/10-1)+max(0,m['body_tilt_peak_deg']/15-1)+
        max(0,roll/5-1)+max(0,rl/5-1)+max(0,abs(m['drift_m'])/.04-1)+
        max(0,over-.1)*5+min(10,m.get('unintended_ground_contact_time_s',0)*5)+min(10,m.get('self_collision_time_s',0)*5))
    return dict(qualified=good,checks=checks,score=1000+100*m['speed_m_s'] if good else -penalty+min(.02,m['speed_m_s']),
                speed_cm_s=100*m['speed_m_s'],absolute_roll_peak_deg=roll,
                absolute_rl_swing_roll_peak_deg=rl)


def build(p):
    g=make_gait(p)
    g['id']='research-bare-lower-leg-crawl'
    g['name']='Research only - foot removed crawl'
    g['metadata'].update(foot_geometry='CAD lower leg with hinged foot assembly removed',
        tested_playback_scale=1.,hardware_validated=False,
        verification='Research only; nominal 6V, zero arm pose, unmeasured bare-leg friction. No foot cap or ball joint invented.')
    return g


def safe_summary(m):
    return {k:m.get(k) for k in ('speed_m_s','signed_drift_m','body_tilt_peak_deg','roll_min_deg','roll_max_deg',
        'rl_swing_roll_min_deg','rl_swing_roll_max_deg','tracking_peak_deg','torque_utilization_peak',
        'fallen','support_loss_time_s','unintended_ground_contact_time_s','slip_distance_m','model_mass_kg','complete_cycles')}


def figures(out,history,comparisons):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    best=-math.inf;xs=[];ys=[]
    for i,r in enumerate(history):
        if r.get('qualified'):best=max(best,r['speed_cm_s'])
        xs.append(i+1);ys.append(best if math.isfinite(best) else np.nan)
    fig,ax=plt.subplots(figsize=(9,4.5))
    ax.plot(xs,ys,'o-',label='Best qualifying speed')
    for method,marker in [('seed','s'),('random','o'),('hill','^')]:
        selected=[(i+1,r['speed_cm_s']) for i,r in enumerate(history) if r.get('method')==method and 'metrics' in r]
        if selected:ax.scatter(*zip(*selected),marker=marker,alpha=.55,label=method+' trial')
    ax.set(xlabel='Completed evaluation',ylabel='Forward speed (cm/s)',title='Foot removed: seeded random search and hill climber')
    ax.grid(alpha=.2);ax.legend();fig.tight_layout();fig.savefig(out/'learning_curve.png',dpi=170);plt.close(fig)
    selected=[r for r in comparisons if 'metrics' in r]
    if selected:
        labels=[r['label'].replace('_','\n') for r in selected]
        fig,axs=plt.subplots(2,2,figsize=(max(11,len(labels)*1.15),8))
        for ax,key,factor,title in zip(axs.flat,['speed_m_s','roll_min_deg','rl_swing_roll_min_deg','torque_utilization_peak'],[100,1,1,1],
                ['Forward speed (cm/s)','Minimum roll (negative = left down)','Minimum roll during rear-left swing','Peak requested / available torque']):
            vals=[r['metrics'][key]*factor for r in selected];bars=ax.bar(labels,vals)
            ax.set_title(title);ax.bar_label(bars,fmt='%.2f',padding=2);ax.tick_params(axis='x',labelsize=7);ax.grid(axis='y',alpha=.15)
        fig.suptitle('Matched geometry controls and optimized comparisons â€” nominal simulation only')
        fig.tight_layout(rect=[0,0,1,.96]);fig.savefig(out/'comparison.png',dpi=170);plt.close(fig)


def main():
    from scripts.bare_leg_sim import run_trial
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--budget',type=int,default=12)
    parser.add_argument('--seed',type=int,default=1931210)
    parser.add_argument('--out',type=Path,default=ROOT/'artifacts/bare_leg_research/run_v1')
    parser.add_argument('--skip-video',action='store_true')
    parser.add_argument('--skip-figures',action='store_true')
    args=parser.parse_args();out=args.out.resolve()
    if (out/'manifest.json').exists():raise ValueError('Use a new output path; prior evidence is preserved')
    out.mkdir(parents=True,exist_ok=True)
    source=json.loads((ROOT/'gaits/forward120/recovered-crawl.json').read_text())
    supported=json.loads((ROOT/'gaits/forward120/supported-crawl.json').read_text())
    hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (
        Path(__file__),ROOT/'scripts/bare_leg_sim.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json')}
    write(out/'manifest.json',dict(seed=args.seed,budget=args.budget,bounds=BOUNDS,gates=GATES,
        methods=['seeded random search','hill climber'],screen_timestep_s=.001,final_timestep_s=.0005,
        optimization_playback_scale=1.,optimization_nominal_bare_mu=.6,hashes=hashes,
        assumptions='Actual CAD lower-leg end, no fixed cap or sphere. All arms at logical0; hardware arm mapping/posture unresolved. CAD mass estimates and 6V torque-speed approximation. Bare plastic friction unmeasured. Screens start in gait phase0, not from real Stand.'))
    rng=random.Random(args.seed);history=[];comparisons=[];best=None;started=time.monotonic()
    base=dict(source['metadata']['parameters']);base['frequency']=source['frequency_hz']*.25
    incumbent=copy.deepcopy(base)
    def evaluate(p,label,method):
        nonlocal best,incumbent
        folder=out/'search'/label
        try:
            gait=build(p);write(folder/'gait.json',gait)
            duration=3+2/gait['frequency_hz']
            print('SEARCH',label,'frequency',gait['frequency_hz'],'duration',duration,flush=True)
            m=run_trial(gait,foot_mode='bare',duration=duration,scale=1.,mu=.6,timestep=.001,record_dir=folder)
            r=dict(label=label,method=method,parameters=p,effective_frequency_hz=gait['frequency_hz'],cycle_period_s=1/gait['frequency_hz'],metrics=m,**assess(m))
        except (ValueError,RuntimeError) as exc:
            r=dict(label=label,method=method,parameters=p,error=str(exc),qualified=False,score=-1e12)
        history.append(r);write(folder/'result.json',r)
        if 'metrics' in r and (best is None or r['score']>best['score']):best=r;incumbent=copy.deepcopy(p)
        write(out/'progress.json',dict(complete=False,elapsed_s=time.monotonic()-started,best=best,history=history))
        print('RESULT',label,r.get('qualified'),r.get('speed_cm_s'),r.get('error'),flush=True)
        return r
    # Baseline and a smaller-lift seed; neither is silently removed for bad results.
    seeds=[base,dict(base,stroke=.035,lift=.015,down=.222,center=.04,duty=.84,frequency=.12,shift=.025),
           dict(base,stroke=.04,lift=.02,down=.225,center=.04,duty=.82,frequency=.18,shift=.03),
           dict(base,stroke=.03,lift=.012,down=.235,center=.025,duty=.87,frequency=.08,shift=.035)]
    for i,p in enumerate(seeds):evaluate(p,f'seed_{i:02d}','seed')
    for i in range(args.budget):
        method='random' if i%2==0 else 'hill'
        for retry in range(8):
            p={k:rng.uniform(*b) if method=='random' else min(b[1],max(b[0],rng.gauss(incumbent[k],.13*(b[1]-b[0])))) for k,b in BOUNDS.items()}
            r=evaluate(p,f'{method}_{i:03d}_{retry}',method)
            if 'metrics' in r:break
    def compare(label,gait,mode,mu,scale=1.,cycles=4,video=False):
        folder=out/'comparison'/label;write(folder/'gait.json',gait)
        print('COMPARE',label,flush=True)
        try:
            m=run_trial(gait,foot_mode=mode,duration=3+(cycles+.005)/(gait['frequency_hz']*scale),scale=scale,mu=mu,timestep=.0005,record_dir=folder,video=video)
            r=dict(label=label,foot_mode=mode,mu=mu,scale=scale,effective_frequency_hz=gait['frequency_hz']*scale,cycle_period_s=1/(gait['frequency_hz']*scale),metrics=m,**assess(m))
        except (ValueError,RuntimeError) as exc:r=dict(label=label,error=str(exc),qualified=False)
        comparisons.append(r);write(out/'comparisons.json',comparisons)
        print('COMPARE_DONE',label,r.get('qualified'),safe_summary(r['metrics']) if 'metrics' in r else r['error'],flush=True)
        return r
    # Identical joint script and timing, shared friction, isolates foot removal.
    compare('supported_hinged_mu06',supported,'hinged',.6,.25)
    compare('supported_bare_mu06',supported,'bare',.6,.25)
    compare('supported_hinged_pads_mu18',supported,'hinged',1.8,.25,video=not args.skip_video)
    selected=None
    if best:
        ranked=sorted((r for r in history if 'metrics' in r),key=lambda r:r['score'],reverse=True)
        for rank,entry in enumerate(ranked[:3]):
            candidate=json.loads((out/'search'/entry['label']/'gait.json').read_text())
            label='optimized_bare_mu06' if rank==0 else f'optimized_bare_mu06_rank{rank+1}'
            result=compare(label,candidate,'bare',.6,video=not args.skip_video)
            if result.get('qualified'):
                selected=dict(source_label=entry['label'],comparison_label=label,gait=candidate,nominal_result=result)
                break
        if selected:
            candidate=selected['gait'];write(out/'selected_gait.json',candidate)
            compare('optimized_hinged_mu06',candidate,'hinged',.6)
            low=compare('optimized_bare_mu035',candidate,'bare',.35)
            high=compare('optimized_bare_mu08',candidate,'bare',.8)
            selected['friction_holdouts_passed']=bool(low.get('qualified') and high.get('qualified'))
            write(out/'selection.json',selected)
        else:
            write(out/'selection.json',dict(nominal_qualified=False,note='No tested ranked coarse candidate passed final gates; none is ready for hardware.'))
    if not args.skip_figures:figures(out,history,comparisons)
    with (out/'learning_curve.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=['evaluation','method','label','qualified','speed_cm_s','effective_frequency_hz','cycle_period_s','score'])
        writer.writeheader()
        for i,r in enumerate(history):writer.writerow(dict(evaluation=i+1,**{k:r.get(k) for k in writer.fieldnames if k!='evaluation'}))
    write(out/'complete.json',dict(complete=True,elapsed_s=time.monotonic()-started,best_coarse=best,selected=selected,history=history,comparisons=comparisons,
        note='Best within this finite search, not global optimum. All candidates research only. Geometry pairs use identical gait/timing/friction; pad-friction case separately labeled.'))
    print('COMPLETE',out,flush=True)

if __name__=='__main__':main()

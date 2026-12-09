"""Checkpointed, finite passive-foot study; no robot/network control.

Outputs research candidates only, never installs a gait. Run one worker to leave
the desktop usable. The catch itself is unmodeled: objective is loaded tipping.
"""
import os
os.environ.setdefault('OMP_NUM_THREADS','1')
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import random
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
from me193.leg_coordinates import MODEL_ID,planar_ik,outward_sign
from me193.shared import validate_gait

BOUNDS=dict(stroke=(.015,.075),lift=(.015,.045),down=(.185,.230),center=(.025,.095),
            duty=(.80,.90),frequency=(.12,.50),shift=(0.,.025))
BASE=dict(stroke=.05,lift=.035,down=.215,center=.075,duty=.8,frequency=.22076943483,shift=0.)
OFFSETS={'fl':0.,'rr':.25,'fr':.5,'rl':.75}


def write(path,obj):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    tmp.replace(path)


def smooth(u):return u*u*u*(10+u*(-15+6*u))


def make_gait(p):
    frames=[]
    for i in range(256):
        phase=i/256;q={'arm_l':0.,'arm_r':0.}
        # Gentle fore/aft body shift away from the next swinging end. This is
        # only planned support transfer, not lateral COM/contact feedback.
        weights={leg:math.exp(4*(math.cos(2*math.pi*(phase-((1+p['duty'])/2-offset)+.04))-1)) for leg,offset in OFFSETS.items()}
        body_x=p['shift']*sum(w*(-1 if leg.startswith('f') else 1) for leg,w in weights.items())/sum(weights.values())
        for leg,offset in OFFSETS.items():
            cycle=(phase+offset)%1
            if cycle<p['duty']:
                sweep=p['stroke']*(.5-cycle/p['duty']);lift=0.
            else:
                u=(cycle-p['duty'])/(1-p['duty'])
                if u<.25:sweep=-p['stroke']/2;lift=p['lift']*smooth(u/.25)
                elif u<.75:sweep=p['stroke']*(-.5+smooth((u-.25)/.5));lift=p['lift']
                else:sweep=p['stroke']/2;lift=p['lift']*(1-smooth((u-.75)/.25))
            h,k=planar_ik(p['center']+outward_sign(leg)*(sweep-body_x),p['down']-lift)
            if abs(h)>math.radians(120) or not 0<=k<=math.radians(120):raise ValueError('Electrical envelope')
            q[leg+'_hip']=h;q[leg+'_knee']=k
        frames.append(dict(phase=phase,positions=q))
    joints={}
    for name in frames[0]['positions']:
        values=[f['positions'][name] for f in frames];lo,hi=min(values),max(values)
        joints[name]=dict(offset_rad=(lo+hi)/2,amplitude_rad=(hi-lo)/2,phase_rad=0.)
    rate=max(abs(frames[(i+1)%256]['positions'][n]-f['positions'][n])*256
             for i,f in enumerate(frames) for n in joints)
    frequency=min(p['frequency'],2.5/rate)
    return validate_gait(dict(schema_version=1,id='research-foot-catch-crawl',name='Research only - passive-foot crawl',
        model_id=MODEL_ID,frequency_hz=frequency,joints=joints,
        trajectory=dict(period_s=1/frequency,frames=frames,front_only=False),
        metadata=dict(allow_turning=False,target_slew_rad_s=5.,hardware_validated=False,
            parameters=p,max_target_joint_rate_rad_s=rate*frequency,
            verification='Research only. Optimized against floor edge tipping, not validated mechanical locking.')))


def assessment(results):
    # Qualification never silently relaxes if all proposals fail.
    valid=all(not m['fallen'] and m['body_tilt_peak_deg']<20 and
              m['loaded_tilt_peak_deg']<30 and m['tracking_peak_deg']<10 and
              m['torque_utilization_peak']<.85 and m['speed_m_s']>.0002 and
              abs(m['drift_m'])<.04 for m in results)
    speed=min(m['speed_m_s'] for m in results)
    penalty=max(m['loaded_tilt_time_s']['30']/(m.get('duration_s',30)*4)+
                max(0,m['loaded_tilt_peak_deg']-20)/60+
                max(0,m['body_tilt_peak_deg']-15)/30+
                max(0,m['tracking_peak_deg']-10)/20+
                max(0,m['torque_utilization_peak']-.85)+
                5*bool(m['fallen'])+max(0,abs(m['drift_m'])-.04)*10 for m in results)
    return dict(qualified=valid,score=(1000+speed*100 if valid else -penalty+max(-.02,min(.02,speed))),worst_speed_m_s=speed)


def main():
    from scripts.foot_catch_sim import run_trial
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=ROOT/'artifacts/foot_catch_research/overnight_v1')
    parser.add_argument('--hours',type=float,default=6.)
    parser.add_argument('--budget',type=int,default=240)
    parser.add_argument('--seed',type=int,default=1931209)
    parser.add_argument('--baseline-only',action='store_true')
    args=parser.parse_args();out=args.out.resolve()
    if (out/'manifest.json').exists():raise ValueError('Use a new output folder to preserve prior evidence')
    out.mkdir(parents=True,exist_ok=True);start=time.monotonic();deadline=start+args.hours*3600
    paths=[Path(__file__),ROOT/'scripts/foot_catch_sim.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json',ROOT/'me193/robot/trajectory_transition.py',ROOT/'me193/leg_coordinates.py']
    hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    write(out/'manifest.json',dict(seed=args.seed,budget=args.budget,hours=args.hours,methods=['random','hillclimber'],
          bounds=BOUNDS,source_hashes=hashes,scale=.25,control_s=.02,search_mu_high=1.8,search_mu_low=.25,
          caveat='Floor tipping surrogate only; real bracket latch, pad ribs, compliance and friction remain unmeasured.',
          qualification='All full/trimmed nominal trials: loaded tilt<30deg; body tilt<20deg; tracking<10deg; utilization<0.85; forward speed>0.2mm/s; lateral drift<40mm; no fall. No automatic hardware publication.'))
    for path in paths:
        target=out/'sources'/path.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(path.read_bytes())
    history=[];best=None;physics=0;rng=random.Random(args.seed)
    def evaluate(gait,label,parameters=None,joint_limit_mode='cad'):
        nonlocal physics,best
        trial_dir=out/label;trial_dir.mkdir(parents=True,exist_ok=True)
        write(trial_dir/'gait.json',gait)
        duration=max(30.,3+2/(gait['frequency_hz']*.25))
        results=[]
        for mode in ('full','sole','trimmed'):
            if time.monotonic()>deadline or (out/'STOP').exists():return None
            print(label,mode,'start',flush=True)
            try:
                m=run_trial(gait,pad_mode=mode,duration=duration,scale=.25,settle=3.,joint_limit_mode=joint_limit_mode,mu_high=1.8)
            except ValueError as error:
                write(trial_dir/'rejected.json',dict(parameters=parameters,pad_mode=mode,error=str(error),qualification=False))
                print(label,'REJECTED',str(error),flush=True)
                return {'rejected':True}
            m['duration_s']=duration;write(trial_dir/(mode+'.json'),m);results.append(m);physics+=1
        result=dict(label=label,parameters=parameters,joint_limit_mode=joint_limit_mode,metrics=results,**assessment(results))
        if joint_limit_mode!='cad':
            result['qualified']=False;result['score']=min(result['score'],-100.)
            result['caveat']='Electrical-range sensitivity only, excluded from qualified selection.'
        write(trial_dir/'result.json',result);history.append(result)
        if best is None or result['score']>best['score']:best=result
        write(out/'progress.json',dict(complete=False,elapsed_s=time.monotonic()-start,physics_calls=physics,best=best,history=history))
        print(label,'qualified',result['qualified'],'score',round(result['score'],4),flush=True)
        return result
    for name in ('four-leg-fast','four-leg-high-clearance','passive-foot-crawl'):
        gait=json.loads((ROOT/'gaits/forward120'/f'{name}.json').read_text())
        result=evaluate(gait,'baselines/'+name,BASE if name=='passive-foot-crawl' else None)
        if result is None:break
        if result.get('rejected'):
            evaluate(gait,'baselines_electrical_sensitivity/'+name,None,joint_limit_mode='electrical')
    incumbent=dict(BASE)
    if not args.baseline_only:
        for i in range(args.budget):
            if time.monotonic()>deadline or (out/'STOP').exists():break
            method='random' if i%2==0 else 'hillclimber'
            p={k:rng.uniform(*b) if method=='random' else max(b[0],min(b[1],rng.gauss(incumbent[k],(b[1]-b[0])*.12))) for k,b in BOUNDS.items()}
            try:gait=make_gait(p)
            except ValueError as error:
                write(out/'rejected'/f'{i:04d}.json',dict(parameters=p,error=str(error)));continue
            result=evaluate(gait,f'{method}/{i:04d}',p)
            if result is None:break
            if best is result:incumbent=dict(p)
    holdouts=[]
    if best and best['joint_limit_mode']=='cad':
        selected=json.loads((out/best['label']/'gait.json').read_text())
        for mode in ('full','trimmed'):
            for name,options in [('low_friction',dict(mu_high=.8)),('high_friction',dict(mu_high=1.8)),
                                 ('low_damping',dict(mu_high=1.8,damping=.0002)),('high_damping',dict(mu_high=1.8,damping=.003)),
                                 ('lean_push',dict(mu_high=1.8,push_N=2.))]:
                if time.monotonic()>deadline or (out/'STOP').exists():break
                m=run_trial(selected,pad_mode=mode,duration=max(30.,3+2/(selected['frequency_hz']*.25)),**options)
                holdouts.append(dict(pad_mode=mode,scenario=name,metrics=m,**assessment([m])))
                write(out/'holdouts.json',holdouts)
    # Save user-facing evidence separately from previously published milestones.
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(9,4));running=-float('inf');ys=[]
    for result in history:running=max(running,result['score']);ys.append(running)
    ax.plot(range(1,len(ys)+1),ys);ax.set(xlabel='Completed paired evaluation',ylabel='Best feasibility-first score',title='Passive-foot research: random search + hillclimber');fig.tight_layout();fig.savefig(out/'search_curve.png');plt.close(fig)
    baselines=[r for r in history if r['label'].startswith('baselines')]
    fig,axes=plt.subplots(1,2,figsize=(12,4))
    labels=[];tilts=[];times=[]
    for r in baselines:
        for m in r['metrics']:
            labels.append(r['label'].split('/')[-1]+'\n'+m['pad_mode']+('\nELEC only' if r['joint_limit_mode']!='cad' else ''))
            tilts.append(m['loaded_tilt_peak_deg']);times.append(m['loaded_tilt_time_s']['30'])
    axes[0].bar(range(len(labels)),tilts);axes[0].set_ylabel('Peak loaded sole tilt (degrees)')
    axes[1].bar(range(len(labels)),times);axes[1].set_ylabel('Summed foot-time above 30 degrees (s)')
    for ax in axes:ax.set_xticks(range(len(labels)),labels,rotation=65,ha='right',fontsize=6)
    fig.tight_layout();fig.savefig(out/'pad_comparison.png');plt.close(fig)
    if best and not (out/'STOP').exists():
        selected=json.loads((out/best['label']/'gait.json').read_text())
        for mode in ('full','sole','trimmed'):
            try:
                run_trial(selected,pad_mode=mode,duration=max(30.,3+1/(selected['frequency_hz']*.25)),
                          record_dir=out/'selected_video'/mode,video=True,joint_limit_mode=best['joint_limit_mode'],mu_high=1.8)
            except Exception as error:
                write(out/'selected_video'/mode/'render_error.json',{'error':str(error)})
    note='Passive-foot tipping research\n\n'+('No qualifying gait found.\n' if not best or not best['qualified'] else 'Candidate passed the tested surrogate gates; physical validation still required.\n')+'\nMechanical bracket locking is NOT modeled. Full versus trimmed pads is a localized-friction hypothesis, not measured rubber geometry. Existing milestone results are preserved.\n\nResults: '+str(out)+'\n'
    (out/'READ_ME.txt').write_text(note,encoding='utf-8')
    for milestone in ('Milestone 9','Milestone 10'):
        folder=ROOT/milestone/'foot_catch_research';folder.mkdir(parents=True,exist_ok=True)
        (folder/'READ_ME.txt').write_text(note,encoding='utf-8')
        (folder/'search_curve.png').write_bytes((out/'search_curve.png').read_bytes())
        (folder/'pad_comparison.png').write_bytes((out/'pad_comparison.png').read_bytes())
    write(out/'complete.json',dict(complete=True,elapsed_s=time.monotonic()-start,physics_calls=physics,
          stopped_by_user=(out/'STOP').exists(),
          holdout_calls=len(holdouts),best=best,history=history,holdouts=holdouts,
          robust_qualified=bool(best and best['qualified'] and len(holdouts)==10 and all(h['qualified'] for h in holdouts)),
          conclusion='Nominal surrogate candidate only; inspect holdouts. Mechanical catch not reproduced.' if best and best['qualified'] else 'No qualifying solution found; do not deploy the best-scoring failed candidate.'))
    print('COMPLETE',physics,'search physics trials',flush=True)


if __name__=='__main__':main()

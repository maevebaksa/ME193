"""Headless, reproducible CAD four-leg crawl/trot search and qualification."""
import argparse,hashlib,json,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial

def write(p,x):Path(p).write_text(json.dumps(x,indent=2,allow_nan=False)+'\n',encoding='utf-8')
def qualifies(m):
    return bool(not m['fallen'] and m['speed_m_s']>0 and m['phase_aligned_base_speed_m_s']>0 and
        abs(m['final_heading_change_deg'])<=15 and m['maximum_heading_error_deg']<=20 and
        abs(m['lateral_displacement_m'])<=max(.02,.2*m['forward_displacement_m']) and m['minimum_joint_limit_margin_rad']>=.02)
def score(m):
    return (m['phase_aligned_base_speed_m_s']-.05*abs(math.radians(m['final_heading_change_deg']))-
        abs(m['lateral_displacement_m'])/m['measured_interval_s']-(1. if m['fallen'] else 0.)-
        10*max(0.,.02-m['minimum_joint_limit_margin_rad']))

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--model-dir',default='models/cad_passive');parser.add_argument('--out',default='artifacts/cad_quadruped_passive');parser.add_argument('--iterations',type=int,default=8);parser.add_argument('--seeds',type=int,nargs='+',default=[0,1,2]);parser.add_argument('--duration',type=float,default=18.);parser.add_argument('--no-video',action='store_true');args=parser.parse_args()
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True);profile=json.loads((Path(args.model_dir)/'profile.json').read_text())
    model=str(Path(args.model_dir)/'robot.xml');manifest=dict(model_id=profile['model_id'],model_sha256=hashlib.sha256(Path(model).read_bytes()).hexdigest(),
        generator_sha256=hashlib.sha256(Path('me193/sim/quadruped.py').read_bytes()).hexdigest(),iterations=args.iterations,seeds=args.seeds,duration_s=args.duration,
        settle_s=3.,slew_rad_s=1.,hardware_validated=False,contact_coefficients_measured=False)
    if (out/'manifest.json').exists() and json.loads((out/'manifest.json').read_text())!=manifest:raise ValueError('Study inputs changed; use a new output directory')
    write(out/'manifest.json',manifest)
    scenarios={label:{name:[.8 if leg.startswith('f') or label=='all_grippy' else .1,.005,.0001] for leg,name in profile['foot_geoms'].items()} for label in ('all_grippy','existing_pads')}
    screens=[]
    for pattern in ('crawl','trot'):
        for label,friction in scenarios.items():
            folder=out/'screens'/f'{pattern}_{label}';folder.mkdir(parents=True,exist_ok=True)
            gait=make_quadruped_gait(profile,pattern=pattern)
            if (folder/'metrics.json').exists():m=json.loads((folder/'metrics.json').read_text())
            else:m=run_trial(gait,model,duration=args.duration,settle=3.,pad_friction=friction,record_dir=folder)
            screens.append(dict(pattern=pattern,scenario=label,metrics=m,score=score(m)));print('screen',pattern,label,m['phase_aligned_base_speed_m_s'],m['final_heading_change_deg'],qualifies(m),flush=True)
    selected=max(screens,key=lambda s:s['score']);pattern=selected['pattern'];scenario=selected['scenario'];friction=scenarios[scenario]
    write(out/'screening.json',dict(trials=screens,selected=selected,selection_note='Family/contact chosen from four baseline trials by penalized score; not a global comparison.'))
    names=('frequency_hz','stroke_m','lift_m','duty_factor','front_x_m','rear_x_m','left_stroke_scale')
    low=np.array([.15,.015,.008,.75 if pattern=='crawl' else .5,.17,-.14,.8]);high=np.array([.65,.06,.03,.88 if pattern=='crawl' else .72,.23,-.06,1.2])
    results=[];records=[];opt=out/'optimization';opt.mkdir(exist_ok=True)
    for method in ('random','hillclimb','cem'):
        for seed in args.seeds:
            rng=np.random.default_rng(seed);center=(low+high)/2;spread=(high-low)*.2;best=None;best_score=-float('inf');best_speed=None;history=[];population=[]
            for iteration in range(args.iterations):
                x=rng.uniform(low,high) if method=='random' else (center if method=='hillclimb' and iteration==0 else np.clip(rng.normal(center,spread),low,high))
                parameters=dict(zip(names,map(float,x)));path=opt/f'{method}_{seed}_{iteration:02d}.json'
                if path.exists():record=json.loads(path.read_text())
                else:
                    try:
                        gait=make_quadruped_gait(profile,pattern=pattern,**parameters)
                        m=run_trial(gait,model,duration=args.duration,settle=3.,pad_friction=friction)
                        record=dict(method=method,seed=seed,iteration=iteration+1,parameters=parameters,gait=gait,metrics=m,score=score(m),qualifies_training=qualifies(m),invalid=False)
                    except ValueError as e:record=dict(method=method,seed=seed,iteration=iteration+1,parameters=parameters,invalid=True,error=str(e))
                    write(path,record)
                records.append(record)
                if not record['invalid']:
                    s=record['score'];population.append((s,x.copy()))
                    if s>best_score:
                        best_score=s;best=record
                        if method=='hillclimb':center=x.copy()
                    m=record['metrics']
                    if not m['fallen']:best_speed=max(best_speed if best_speed is not None else -float('inf'),m['phase_aligned_base_speed_m_s'])
                history.append(dict(iteration=iteration+1,best_speed_m_s=best_speed,best_score=None if best is None else best_score,invalid=record['invalid']))
                if method=='cem' and (iteration+1)%4==0 and population:
                    elite=np.array([v for _,v in sorted(population,key=lambda item:item[0],reverse=True)[:2]]);center=elite.mean(0);spread=np.maximum(elite.std(0),(high-low)*.06);population=[]
                print(method,seed,iteration,record.get('metrics',{}).get('phase_aligned_base_speed_m_s'),record.get('qualifies_training'),record.get('error'),flush=True)
            result=dict(method=method,seed=seed,best=best,history=history);results.append(result);write(opt/f'{method}_{seed}_summary.json',result)
    valid=[r for r in records if not r['invalid'] and not r['metrics']['fallen']]
    candidates=sorted(valid,key=lambda r:(r['qualifies_training'],r['score']),reverse=True)[:3];verified=[]
    for i,record in enumerate(candidates):
        checks={}
        for duration in (30,60):
            folder=out/f'candidate_{i}_{duration}s';folder.mkdir(exist_ok=True)
            if (folder/'metrics.json').exists():m=json.loads((folder/'metrics.json').read_text())
            else:m=run_trial(record['gait'],model,duration=duration,settle=5.,pad_friction=friction,record_dir=folder)
            checks[str(duration)]=m;print('verification',i,duration,m['phase_aligned_base_speed_m_s'],m['final_heading_change_deg'],qualifies(m),flush=True)
        verified.append(dict(source=record,metrics=checks,qualifies=all(qualifies(m) for m in checks.values())))
    eligible=[r for r in verified if r['qualifies']]
    winner=max(eligible,key=lambda r:r['metrics']['60']['phase_aligned_base_speed_m_s']) if eligible else None
    if winner:
        gait=winner['source']['gait'];gait['metadata'].update(pad_friction=friction,contact_scenario=scenario,selection='Best tested30/60-second qualified four-leg candidate')
        write(out/'best_gait.json',gait)
        if not args.no_video:run_trial(gait,model,duration=30,settle=5.,pad_friction=friction,record_dir=out/'best_video',video=True)
    write(out/'summary.json',dict(manifest=manifest,screening=screens,selected_pattern=pattern,selected_scenario=scenario,verified=verified,winner=winner,
        status='Qualified candidate found' if winner else 'No candidate passed all30/60-second qualification gates; further refinement required.'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,3,figsize=(14,4),sharey=True)
    for ax,method in zip(axes,('random','hillclimb','cem')):
        arr=np.array([[float('nan') if h['best_speed_m_s'] is None else h['best_speed_m_s']*100 for h in r['history']] for r in results if r['method']==method]);x=np.arange(1,args.iterations+1);mean=np.mean(arr,axis=0);std=np.std(arr,axis=0)
        ax.plot(x,mean);ax.fill_between(x,mean-std,mean+std,alpha=.2);ax.set(title=method,xlabel='Evaluation');ax.grid(alpha=.2)
    axes[0].set_ylabel('Best upright cycle-aligned base speed(cm/s)\nMean +/- SD across seeds');fig.tight_layout();fig.savefig(out/'learning_curves.png',dpi=170);plt.close(fig)

if __name__=='__main__':main()

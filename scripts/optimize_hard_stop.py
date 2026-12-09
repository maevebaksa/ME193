"""Seeded gait search within fixed Stand-centered 60-degree passive stops."""
import os
os.environ.setdefault('OMP_NUM_THREADS','1');os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import argparse,json,math,random,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
from scripts.optimize_foot_catch import make_gait,write,assessment
from scripts.foot_catch_sim import to_cad,wrap
from me193.robot.standing import standing_pose

BOUNDS=dict(stroke=(.020,.065),lift=(.010,.026),down=(.212,.234),center=(.015,.060),duty=(.80,.86),frequency=(.20,.55),shift=(0.,.020))


def planned_clearance(gait,profile,reference):
    center=to_cad(profile,reference);margin=180.
    for frame in gait['trajectory']['frames']:
        cad=to_cad(profile,frame['positions'])
        for leg in ('fl','fr','rl','rr'):
            ankle=wrap(-cad[leg+'_hip']-cad[leg+'_knee'])
            mid=wrap(-center[leg+'_hip']-center[leg+'_knee'])
            margin=min(margin,30-abs(math.degrees(wrap(ankle-mid))))
    return margin


def assess_hard(m):
    a=assessment([m]);over=m['hard_stop']['max_overtravel_deg']
    ok=a['qualified'] and over<=.1 and m['loaded_tilt_peak_deg']<20
    penalty=max(0,over-.1)*10+max(0,m['loaded_tilt_peak_deg']-20)/20
    return dict(qualified=ok,score=1000+100*m['speed_m_s'] if ok else min(a['score'],0)-penalty,
                max_overtravel_deg=over,speed_cm_s=100*m['speed_m_s'])


def main():
    from scripts.hard_stop_sim import run_trial
    p=argparse.ArgumentParser();p.add_argument('--budget',type=int,default=32);p.add_argument('--out',type=Path,default=ROOT/'artifacts/hard_stop_research/search_v1');args=p.parse_args()
    out=args.out
    if (out/'manifest.json').exists():raise ValueError('Existing study preserved')
    profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text());config=json.loads((ROOT/'configs/robot-forward120.json').read_text());reference=standing_pose(config)
    source=json.loads((ROOT/'artifacts/foot_catch_research/overnight_v1/hillclimber/0423/gait.json').read_text());base=source['metadata']['parameters']
    write(out/'manifest.json',dict(methods=['seeded random search','hillclimber'],seed=1936030,budget=args.budget,bounds=BOUNDS,
        hinge_reference=reference,hinge_offsets_deg=[-30,30],planning_margin_deg=2,physics_overtravel_gate_deg=.1,
        scale=.25,mu_high=1.8,timestep=.0005,stop_timeconst=.001,limit_activation_margin_deg=.25,assumptions='Fixed stiff numerical stops with 0.25 degree internal activation margin, not measured printed bumper or actual rubber latch. No source coordinate or motor calibration changes.'))
    rng=random.Random(1936030);history=[];best=None;start=time.time();incumbent=dict(base,center=.035,stroke=.04,down=.228,lift=.012)
    def evaluate(gait,label,parameters):
        nonlocal best,incumbent
        folder=out/label;write(folder/'gait.json',gait)
        print(label,'start',flush=True)
        try:
            m=run_trial(gait,duration=max(30.,3+2/(gait['frequency_hz']*.25)),pad_mode='full',mu_high=1.8,stop_timeconst=.001)
            result=dict(label=label,parameters=parameters,metrics=m,**assess_hard(m))
            margin=planned_clearance(gait,profile,reference)
            result['planned_margin_deg']=margin
            result['dynamics_passed']=result['qualified']
            if margin<2:
                result['qualified']=False
                result['score']=min(result['score'],0.)-(2-margin)
        except ValueError as e:
            write(folder/'rejected.json',dict(error=str(e),parameters=parameters));print(label,'REJECTED',str(e),flush=True);return None
        history.append(result);write(folder/'result.json',result)
        if best is None or result['score']>best['score']:
            best=result
            if parameters:incumbent=dict(parameters)
        write(out/'progress.json',dict(complete=False,elapsed_s=time.time()-start,best=best,history=history))
        print(label,'passed',result['qualified'],'cm/s',round(result['speed_cm_s'],4),'overtravel',round(result['max_overtravel_deg'],5),flush=True)
        return result
    # Baseline can expose incompatibility; it is not screened away.
    evaluate(source,'baseline_recovered',base)
    for i,center in enumerate((.025,.035,.045)):
        params=dict(base,center=center,stroke=.04,down=.228,lift=.012)
        try:gait=make_gait(params)
        except ValueError:continue
        if planned_clearance(gait,profile,reference)>=2:evaluate(gait,f'screen/{i:02d}',params)
    for i in range(args.budget):
        method='random' if i%2==0 else 'hill'
        for retry in range(100):
            params={k:rng.uniform(*b) if method=='random' else max(b[0],min(b[1],rng.gauss(incumbent[k],.12*(b[1]-b[0])))) for k,b in BOUNDS.items()}
            try:gait=make_gait(params)
            except ValueError:continue
            if planned_clearance(gait,profile,reference)>=2:break
        else:continue
        evaluate(gait,f'{method}/{i:03d}',params)
    validations=[]
    if best:
        selected=json.loads((out/best['label']/'gait.json').read_text())
        for name,options in [('eight_cycles',{}),('half_timestep',dict(timestep=.00025)),('lower_friction',dict(mu_high=1.2)),('trimmed',dict(pad_mode='trimmed'))]:
            kwargs=dict(duration=3+8/(selected['frequency_hz']*.25),pad_mode='full',mu_high=1.8,stop_timeconst=.001);kwargs.update(options)
            print('validation',name,flush=True)
            m=run_trial(selected,record_dir=out/'validation'/name,**kwargs)
            v=dict(name=name,metrics=m,**assess_hard(m));validations.append(v);write(out/'validations.json',validations)
        # A short video is evidence only; all validation status is retained.
        run_trial(selected,duration=3+2/(selected['frequency_hz']*.25),pad_mode='full',mu_high=1.8,record_dir=out/'selected_video',video=True)
    write(out/'complete.json',dict(complete=True,best=best,history=history,validations=validations,
        all_validation_passed=bool(best and best['qualified'] and len(validations)==4 and all(v['qualified'] for v in validations)),elapsed_s=time.time()-start))
    print('COMPLETE',flush=True)


if __name__=='__main__':main()

"""Two-seed CEM-to-hill turning study with hard maximum-excursion gates.

Research only: no controller library or physical robot is modified. The caller
must explicitly select the audited model directory before any physics runs.
"""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
from pathlib import Path
import argparse,copy,hashlib,json,math,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.turning_v2 import DEFAULTS,make_turn
from me193.sim.runner import run_trial
from me193.sim.stability import StabilityObserver
from me193.shared import validate_gait

ROOT=Path(__file__).resolve().parents[1]
BOUNDS=dict(frequency_hz=(.25,1.4),stroke_m=(.025,.14),lift_m=(.025,.065),duty_factor=(.55,.9),
            inner_ratio=(-1.8,.2),rear_stroke_scale=(.6,1.4),inner_rear_scale=(.6,1.4),
            front_x_m=(.12,.20),rear_x_m=(-.22,-.10),stance_z_m=(-.225,-.18),
            inside_height_offset_m=(-.008,.008),rear_phase_cycles=(.20,.80),
            weight_shift_x_m=(0.,.04),weight_shift_roll_rad=(0.,.08),
            weight_shift_lead_cycles=(-.04,.08),arm_angle=(-.6,0.))

def write(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def assess(m,direction,max_excursion_m):
    sign=1 if direction=='left'else-1
    yaw=sign*m['unwrapped_heading_change_deg'];interval=m['measured_interval_s'];rate=yaw/interval
    excursion=m['stability']['max_com_excursion_m'];margin=m['minimum_joint_limit_margin_rad'];tilt=m['maximum_body_tilt_deg']
    if not all(math.isfinite(float(v))for v in (yaw,interval,rate,excursion,margin,tilt)):raise ValueError('Non-finite trial observations')
    gates=dict(no_fall=not m['fallen'],feet_upright=m['feet_never_inverted'],joint_clearance=margin>=.03,
               body_tilt=tilt<=10.,foot_lift=m['foot_lift']['all_feet_lift'],correct_direction=yaw>3.,
               enough_cycles=m['foot_lift']['complete_cycles']>=3,maximum_excursion=excursion<=max_excursion_m,
               no_nonfoot_ground_contact=m['stability']['nonfoot_ground_contact_steps']==0)
    valid=all(gates.values());fractions=[v['cycle_fraction']for v in m['foot_lift']['legs'].values()]
    violations=dict(fall=20.*float(m['fallen']),inversion=10.*float(not m['feet_never_inverted']),
                    joint=8*max(0.,.03-margin)/.03,tilt=3*max(0.,tilt-10.)/10.,
                    excursion=4*max(0.,excursion-max_excursion_m)/max_excursion_m,
                    lift=2*float(np.mean([max(0.,.9-v)/.9 for v in fractions])),
                    direction=2*max(0.,3.-yaw)/3.,cycles=max(0,3-m['foot_lift']['complete_cycles']),
                    nonfoot=10.*m['stability']['nonfoot_ground_contact_steps']/max(1,m['stability']['samples']))
    # Every valid gait outranks every invalid gait. Invalid candidates still give
    # graded feasibility progress; they can never become a qualified winner.
    score=100.+rate-10.*excursion/interval if valid else -1.-sum(violations.values())
    return dict(valid=valid,gates=gates,score=score,violation_terms=violations,
                signed_yaw_rate_deg_s=rate,max_com_excursion_m=excursion,
                net_com_translation_m=math.hypot(m['forward_displacement_m'],m['lateral_displacement_m']))

def converted_old_parameters(old,mirror=False):
    p=dict(DEFAULTS);p.update(old);p.update(front_x_m=.17,rear_x_m=-.2,rear_phase_cycles=.25,
                                           phase_origin_cycles=.5 if mirror else 0.,inner_rear_scale=1.,
                                           inside_height_offset_m=0.,weight_shift_lead_cycles=.04)
    return p

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-dir',required=True);parser.add_argument('--direction',choices=['left','right'],required=True)
    parser.add_argument('--out',required=True);parser.add_argument('--seeds',nargs='+',type=int,default=[19391,19392])
    parser.add_argument('--cem',type=int,default=32);parser.add_argument('--hill',type=int,default=16)
    parser.add_argument('--duration',type=float,default=20.);parser.add_argument('--settle',type=float,default=5.)
    parser.add_argument('--max-excursion',type=float,default=.06);parser.add_argument('--validate',action='store_true')
    parser.add_argument('--dry-check',action='store_true',help='Validate inputs and warm IK only; no physics or study writes')
    args=parser.parse_args()
    if args.cem<=0 or args.cem%8 or args.hill<0:raise ValueError('CEM budget must be a positive multiple of8; hill budget nonnegative')
    if args.duration<=args.settle or args.max_excursion<=0:raise ValueError('Invalid trial window or excursion bound')
    model_dir=Path(args.model_dir).resolve();model=model_dir/'robot.xml';profile_path=model_dir/'profile.json'
    profile=json.loads(profile_path.read_text(encoding='utf-8'));out=Path(args.out)
    sources=[Path(__file__),ROOT/'me193/sim/turning_v2.py',ROOT/'me193/sim/runner.py',ROOT/'me193/sim/stability.py',
             ROOT/'me193/sim/clearance.py',ROOT/'me193/cad/kinematics.py',ROOT/'me193/shared.py',ROOT/'me193/trajectory.py',model,profile_path]
    warm_specs=[dict(name='new_reference',parameters=dict(DEFAULTS))]
    for old_direction in (args.direction,'left'if args.direction=='right'else'right'):
        for old_folder in sorted((ROOT/'artifacts/cad_turn_optimization').glob(old_direction+'_seed*')):
            best_path=old_folder/'best.json'
            if not best_path.exists():continue
            old=json.loads(best_path.read_text(encoding='utf-8'));gait_path=old_folder/old['trial']/'gait.json'
            mirror=old_direction!=args.direction;p=converted_old_parameters(old['parameters'],mirror)
            spec=dict(name=('mirrored_'if mirror else'retargeted_')+old_folder.name,parameters=p,source_path=str(gait_path),source_sha256=hashlib.sha256(gait_path.read_bytes()).hexdigest())
            if not mirror:
                g=json.loads(gait_path.read_text(encoding='utf-8'));old_model=g['model_id'];g['model_id']=profile['model_id'];g['id']='research-turn-v2-warm-'+args.direction
                g['metadata'].update(research_only=True,retargeted_from_model_id=old_model,requested_turn=args.direction,target_slew_rad_s=5.,allow_turning=False)
                spec['gait']=validate_gait(g)
            warm_specs.append(spec)
    compact=dict(DEFAULTS,front_x_m=.14,rear_x_m=-.14,stance_z_m=-.215,stroke_m=.04,frequency_hz=.55,weight_shift_x_m=.015)
    for name,rho,duty,frequency in [('compact_crawl',.25,.82,.55),('reverse_crawl',.75,.82,.55),('compact_trot',.5,.65,.7)]:
        warm_specs.append(dict(name=name,parameters=dict(compact,rear_phase_cycles=rho,duty_factor=duty,frequency_hz=frequency)))
    if args.dry_check:
        for spec in warm_specs:
            try:g=spec.get('gait')or make_turn(profile,spec['parameters'],args.direction);print(spec['name'],'IK valid',len(json.dumps(g)))
            except ValueError as error:print(spec['name'],'IK rejected',str(error))
        return
    manifest=dict(model_id=profile['model_id'],direction=args.direction,seeds=args.seeds,
                  sequence='CEM32 then hill16 per seed; warm-start physics separate',cem_evaluations=args.cem,hill_evaluations=args.hill,
                  bounds=BOUNDS,duration_s=args.duration,settle_s=args.settle,max_com_excursion_m=args.max_excursion,
                  long_validation_excursion_m=.15,control_interval_s=.02,target_slew_rad_s=5.,initial_sole_clearance_m=.003,
                  cem_population=8,cem_elites=3,cem_sigma_initial=.18,cem_sigma_floor=.03,hill_sigma_initial=.10,
                  hill_sigma_min=.025,hill_sigma_max=.2,hill_sigma_success_multiplier=1.1,hill_sigma_failure_multiplier=.9,
                  objective='100 + signed yaw deg/s -10*maximum COM excursion /time, only after all hard gates; graded negative feasibility score otherwise',
                  hard_gates=dict(lift=True,max_body_tilt_deg=10.,minimum_actual_joint_margin_rad=.03,no_inversion=True,no_fall=True,no_nonfoot_ground_contact=True),
                  phase_origin_policy='Common best warm-start phase origin retained; rear phase offset optimized continuously',
                  warm_specs=[{k:v for k,v in spec.items()if k!='gait'}for spec in warm_specs],
                  sources={str(f.relative_to(ROOT))if f.is_relative_to(ROOT)else str(f):hashlib.sha256(f.read_bytes()).hexdigest()for f in sources})
    if(out/'manifest.json').exists()and json.loads((out/'manifest.json').read_text(encoding='utf-8'))!=json.loads(json.dumps(manifest)):raise ValueError('Study inputs changed; use a fresh output directory')
    write(out/'manifest.json',manifest)
    for f in sources:
        relative=f.relative_to(ROOT)if f.is_relative_to(ROOT)else Path(f.name);target=out/'sources'/relative;target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(f.read_bytes())
    def evaluate(p,path,gait=None,proposal_metadata=None):
        if path.exists():
            r=json.loads(path.read_text(encoding='utf-8'));assert r['parameters']==p,'Cached proposal differs';return r
        try:g=gait or make_turn(profile,p,args.direction)
        except ValueError as error:
            r=dict(parameters=p,invalid_ik=True,error=str(error),**(proposal_metadata or {}));write(path,r);return r
        m=run_trial(g,model,duration=args.duration,settle=args.settle,paddle_slew_rad_s=5.,initial_sole_clearance_m=.003,
                    control_interval_s=.02,observer=StabilityObserver(settle_s=args.settle))
        r=dict(parameters=p,gait=g,metrics=m,invalid_ik=False,**assess(m,args.direction,args.max_excursion),**(proposal_metadata or {}));write(path,r);return r
    warm=[]
    for spec in warm_specs:
        r=evaluate(spec['parameters'],out/'warm'/f"{spec['name']}.json",spec.get('gait'),dict(warm_name=spec['name']))
        warm.append(r);print('warm',spec['name'],r.get('signed_yaw_rate_deg_s'),r.get('max_com_excursion_m'),r.get('valid'),r.get('error'),flush=True)
    feasible=[r for r in warm if not r['invalid_ik']]
    if not feasible:raise RuntimeError('All warm starts violate geometry; no physics winner exists')
    initial=max(feasible,key=lambda r:r['score']);write(out/'selected_warm_start.json',initial)
    names=list(BOUNDS);low=np.array([BOUNDS[n][0]for n in names]);high=np.array([BOUNDS[n][1]for n in names]);span=high-low
    runstates={};allrecords=list(feasible)
    for seed in args.seeds:
        runstates[seed]=dict(rng=np.random.default_rng(seed),best=copy.deepcopy(initial),center=np.clip(np.array([initial['parameters'][n]for n in names]),low,high),
                             sigma=np.full(len(names),.18)*span,population=[],hill_sigma=.10,attempts=0,history=[],records=[],best_yaw=initial['signed_yaw_rate_deg_s']if initial['valid']else 0.)
    def checkpoint():
        valid=[r for r in allrecords if r['valid']]
        progress=dict(completed_optimizer_physics=sum(len(s['records'])for s in runstates.values()),
                      invalid_optimizer_proposals=sum(s['attempts']-len(s['records'])for s in runstates.values()),
                      warm_physics=len(feasible),warm_ik_rejections=len(warm)-len(feasible),
                      counts={str(k):len(v['records'])for k,v in runstates.items()},
                      best_valid=max(valid,key=lambda r:r['score'])if valid else None,
                      best_feasibility=max(allrecords,key=lambda r:r['score']))
        write(out/'progress.json',progress)
    checkpoint()
    for stage,count in [('cem',args.cem),('hill',args.hill)]:
        for iteration in range(count):
            for seed,state in runstates.items():
                for retry in range(1000):
                    attempt=state['attempts'];state['attempts']+=1
                    if stage=='cem':raw=state['rng'].normal(state['center'],state['sigma'])
                    else:raw=state['rng'].normal(np.array([state['best']['parameters'][n]for n in names]),span*state['hill_sigma'])
                    vector=np.clip(raw,low,high);p=dict(initial['parameters']);p.update({name:float(value)for name,value in zip(names,vector)})
                    r=evaluate(p,out/f'seed_{seed}'/f'proposal_{attempt:04d}.json',proposal_metadata=dict(stage=stage,stage_iteration=iteration+1,seed=seed,proposal_index=attempt,raw_proposal=raw.tolist()))
                    if r['invalid_ik']:continue
                    previous=state['best']['score'];state['records'].append(r);allrecords.append(r)
                    if r['score']>previous:state['best']=r
                    if r['valid']:state['best_yaw']=max(state['best_yaw'],r['signed_yaw_rate_deg_s'])
                    state['history'].append(dict(stage=stage,stage_iteration=iteration+1,physics_evaluation=len(state['records']),proposal_index=attempt,
                                                 score=r['score'],valid=r['valid'],yaw_rate=r['signed_yaw_rate_deg_s'],max_excursion=r['max_com_excursion_m'],
                                                 best_score=state['best']['score'],best_valid_yaw_rate=state['best_yaw']))
                    if stage=='cem':
                        state['population'].append((vector,r['score']))
                        if len(state['population'])==8:
                            pool=state['population']+[(np.array([state['best']['parameters'][n]for n in names]),state['best']['score'])]
                            elite=np.array([v[0]for v in sorted(pool,key=lambda v:v[1],reverse=True)[:3]])
                            state['center']=elite.mean(axis=0);state['sigma']=np.maximum(elite.std(axis=0),.03*span);state['population']=[]
                    else:state['hill_sigma']=float(np.clip(state['hill_sigma']*(1.1 if r['score']>previous else .9),.025,.2))
                    write(out/f'seed_{seed}'/'checkpoint.json',dict(history=state['history'],best=state['best'],attempts=state['attempts'],rng_state=state['rng'].bit_generator.state,
                          center=state['center'].tolist(),sigma=state['sigma'].tolist(),population=[dict(parameters=v.tolist(),score=s)for v,s in state['population']],hill_sigma=state['hill_sigma']))
                    checkpoint();print(args.direction,seed,stage,iteration+1,'yaw',round(r['signed_yaw_rate_deg_s'],3),'excursion',round(r['max_com_excursion_m'],4),'valid',r['valid'],'best yaw',round(state['best_yaw'],3),flush=True);break
                else:raise RuntimeError('No feasible IK proposal after1000 attempts')
    valid=sorted([r for r in allrecords if r['valid']],key=lambda r:r['score'],reverse=True)
    result=dict(completed=True,optimizer_physics=sum(len(s['records'])for s in runstates.values()),invalid_ik=sum(s['attempts']-len(s['records'])for s in runstates.values()),
                warm_physics=len(feasible),best_valid=valid[0]if valid else None,seed_results={str(k):dict(best=v['best'],history=v['history'])for k,v in runstates.items()})
    write(out/'complete.json',result)
    if args.validate:
        checked=[];seen=set()
        for r in valid:
            key=hashlib.sha256(json.dumps(r['gait']['trajectory']['frames'],sort_keys=True).encode()).hexdigest()
            if key in seen:continue
            seen.add(key);checks={};folders={}
            for duration in (30,60):
                folder=out/'validation'/f'candidate_{len(checked)}_{duration}s';folders[str(duration)]=str(folder)
                if(folder/'metrics.json').exists():
                    assert json.loads((folder/'gait.json').read_text())==r['gait'];m=json.loads((folder/'metrics.json').read_text())
                else:m=run_trial(r['gait'],model,duration=duration,settle=5.,paddle_slew_rad_s=5.,initial_sole_clearance_m=.003,control_interval_s=.02,
                                 observer=StabilityObserver(settle_s=5.,record_path=folder/'stability.csv'),record_dir=folder)
                checks[str(duration)]=dict(metrics=m,assessment=assess(m,args.direction,.15));print('holdout',args.direction,duration,checks[str(duration)]['assessment'],flush=True)
            checked.append(dict(source=r,checks=checks,folders=folders,valid=all(c['assessment']['valid']for c in checks.values())))
            if len(checked)==2:break
        write(out/'validation.json',checked)

if __name__=='__main__':main()

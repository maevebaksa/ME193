"""Local Cartesian paddle search around a verified posture, followed by long checks."""
import argparse
import copy
import hashlib
import itertools
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.shared import validate_gait
from me193.sim.cartesian_paddle import make_cartesian_paddle
from me193.sim.optimize import optimize,plot_study
from me193.sim.runner import run_trial


def write(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed-candidate',default='artifacts/cad_cartesian/triangle_02.json')
    parser.add_argument('--out',default='artifacts/cad_cartesian_optimization')
    parser.add_argument('--model',default='models/cad/robot.xml')
    parser.add_argument('--profile',default='models/cad/profile.json')
    parser.add_argument('--iterations',type=int,default=12)
    parser.add_argument('--seeds',type=int,nargs='+',default=[0,1,2])
    parser.add_argument('--slew',type=float,default=1.)
    parser.add_argument('--no-video',action='store_true')
    parser.add_argument('--straight-search',action='store_true',help='Search left/right stroke and height balance with heading penalties')
    args=parser.parse_args()
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    model=Path(args.model);profile=json.loads(Path(args.profile).read_text())
    seed_record=json.loads(Path(args.seed_candidate).read_text());baseline=validate_gait(seed_record['gait'])
    metadata=baseline['metadata'];initial=baseline['trajectory']['frames'][0]['positions']
    rear={name:initial[name] for name in ('rl_hip','rl_knee','rr_hip','rr_knee')}
    front_hip,front_knee=metadata['front_hip_rad'],metadata['front_knee_rad']
    mode=metadata['mode']
    friction={name:[.8 if leg in ('fl','fr') else .1,.005,.0001] for leg,name in profile['foot_geoms'].items()}
    names=('frequency_hz','stroke_m','lift_m','duty_factor')
    low=[.15,.02,.01,.5];high=[.5,.06,.035,.8]
    if args.straight_search:
        names+=('left_stroke_scale','right_stroke_scale','left_height_offset_m','right_height_offset_m')
        low += [.4,.4,-.015,-.015];high += [1.6,1.6,.015,.015]
    manifest={'model_id':profile['model_id'],'model_sha256':hashlib.sha256(model.read_bytes()).hexdigest(),
        'profile_sha256':hashlib.sha256(Path(args.profile).read_bytes()).hexdigest(),
        'seed_candidate_sha256':hashlib.sha256(Path(args.seed_candidate).read_bytes()).hexdigest(),
        'fixed_front_hip_rad':front_hip,'fixed_front_knee_rad':front_knee,'fixed_rear_pose':rear,'mode':mode,
        'bounds':dict(zip(names,zip(low,high))),'pad_friction':friction,'paddle_slew_rad_s':args.slew,
        'methods':['random','hillclimb','cem'],'seeds':args.seeds,'iterations_per_run':args.iterations,
        'duration_s':18.,'settle_s':3.,'objective_speed':'phase_aligned_base_speed_m_s',
        'invalid_candidate_policy':'record reason and parameters; count evaluation; no substitute gait',
        'servo_bus_voltage_v':6,'hardware_validated':False}
    # Normalize tuples to the JSON representation used by resumed runs.
    manifest=json.loads(json.dumps(manifest))
    if args.straight_search:
        manifest.update(duration_s=30.,heading_weight=.05,lateral_velocity_weight=1.,contact_edge_coverage='user confirmed pads cover contact edges; friction coefficients assumed')
    if (out/'manifest.json').exists() and json.loads((out/'manifest.json').read_text())!=manifest:
        raise ValueError('Study inputs changed; use another output directory')
    write(out/'manifest.json',manifest)
    def factory(parameters):
        return validate_gait(make_cartesian_paddle(profile,**parameters,front_hip_rad=front_hip,
            front_knee_rad=front_knee,rear_pose=rear,mode=mode))
    if not (out/'bounds_preflight.json').exists():
        checks=[]
        for corner in itertools.product(*zip(low,high)):
            parameters=dict(zip(names,corner))
            try:
                factory(parameters);checks.append({'parameters':parameters,'valid':True})
            except ValueError as exc:
                checks.append({'parameters':parameters,'valid':False,'error':str(exc)})
        write(out/'bounds_preflight.json',checks)
        print('Bounds preflight:',sum(item['valid'] for item in checks),'/',len(checks),'valid corners',flush=True)
    results=[]
    for method in manifest['methods']:
        for seed in args.seeds:
            destination=out/'optimization'/f'{method}_{seed}.json'
            if destination.exists():result=json.loads(destination.read_text())
            else:
                print(f'Cartesian {method}, seed {seed}, {args.iterations} evaluations',flush=True)
                result=optimize(method,args.iterations,seed,model_path=model,duration=manifest['duration_s'],
                    gait_factory=factory,parameter_bounds=(names,low,high),speed_metric='phase_aligned_base_speed_m_s',
                    heading_weight=manifest.get('heading_weight',0.),lateral_velocity_weight=manifest.get('lateral_velocity_weight',0.),
                    invalid_candidates='record',trial_options={'settle':3.,'pad_friction':friction,'paddle_slew_rad_s':args.slew})
                write(destination,result)
            results.append(result)
    plot_study(results,out/'optimization',args.iterations)
    pool=[]
    for result in results:
        for entry in result['history']:
            if not entry.get('invalid',False) and not entry['fallen']:
                pool.append({'method':result['method'],'seed':result['seed'],**entry})
    pool.sort(key=lambda item:item['score'],reverse=True)
    candidates=[];seen=set()
    for entry in pool:
        identity=json.dumps(entry['parameters'],sort_keys=True)
        if identity in seen:continue
        seen.add(identity);candidates.append(entry)
        if len(candidates)==3:break
    def trial(gait,directory,duration,settle,video=False):
        directory=out/directory
        if (directory/'metrics.json').exists() and (not video or (directory/'gait.mp4').exists()):
            cached=json.loads((directory/'metrics.json').read_text())
            if 'maximum_heading_error_deg' in cached and 'minimum_joint_limit_margin_rad' in cached:return cached
        print('Cartesian verification:',directory,flush=True)
        return run_trial(gait,model,duration=duration,settle=settle,record_dir=directory,
            pad_friction=friction,paddle_slew_rad_s=args.slew,video=video)
    def verify(gait,label,source):
        thirty=trial(gait,label+'/30s',30.,3.)
        sixty=trial(gait,label+'/60s',60.,5.)
        valid=all(not m['fallen'] and m.get('minimum_joint_limit_margin_rad',-1)>=.02 and all(m[key]>0 for key in ('speed_m_s','phase_aligned_speed_m_s','phase_aligned_base_speed_m_s')) for m in (thirty,sixty))
        straight=all(abs(m.get('final_heading_change_deg',float('inf'))) <= 15 and
            m.get('maximum_heading_error_deg',float('inf')) <=20 and
            abs(m['lateral_displacement_m']) <= max(.02,.2*m['forward_displacement_m']) for m in (thirty,sixty))
        return {'source':source,'gait':gait,'thirty_seconds':thirty,'sixty_seconds':sixty,'positive_upright_both_windows':valid,'straight_both_windows':straight}
    verified=[verify(baseline,'baseline',{'kind':'verified-posture seed baseline'})]
    for rank,entry in enumerate(candidates,1):
        verified.append(verify(factory(entry['parameters']),f'top3/rank_{rank}',entry))
    good=[candidate for candidate in verified if candidate['positive_upright_both_windows'] and candidate['straight_both_windows']]
    winner=max(good,key=lambda candidate:candidate['sixty_seconds']['phase_aligned_base_speed_m_s']) if good else None
    report={'manifest':manifest,'candidate_selection':'Top three unique upright penalized training scores plus original baseline',
        'verification':verified,'winner':winner,'invalid_candidates':sum(bool(e.get('invalid')) for r in results for e in r['history']),
        'selection_metric':'60s phase-aligned base speed; both30s and60s positive COM/base, upright, endpoint heading <=15deg, maximum heading <=20deg, lateral <=max(.02m,.2*forward)',
        'hardware_validated':False,'video_status':'pending' if winner and not args.no_video else 'not_requested'}
    write(out/'summary.json',report)
    if not winner:
        print('No candidate passes long positive-upright-straight gates; no gait published.',flush=True)
        return
    gait=copy.deepcopy(winner['gait']);gait['id']='cad-cartesian-optimized';gait['name']='CAD front paddle · verified Cartesian candidate'
    gait.setdefault('metadata',{}).update(hardware_validated=False,sustained_simulation_verified=True,
        verification_seconds=[30,60],paddle_slew_rad_s=args.slew,servo_bus_voltage_v=6,
        pad_friction=friction,phase_aligned_base_speed_m_s=winner['sixty_seconds']['phase_aligned_base_speed_m_s'],
        whole_body_speed_m_s=winner['sixty_seconds']['speed_m_s'])
    write(out/'best_gait.json',gait);write('gaits/cad/optimized-cartesian.json',gait)
    print('PUBLISHED verified Cartesian candidate:',gait['metadata'],flush=True)
    if not args.no_video:
        report['video_metrics']=trial(gait,'best_video',30.,3.,video=True)
        report['video_status']='recorded';write(out/'summary.json',report)
    print('Cartesian optimization complete:',out,flush=True)


if __name__=='__main__':main()

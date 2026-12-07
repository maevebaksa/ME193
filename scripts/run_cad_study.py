# HISTORICAL rigid-foot workflow. Current physics: run_quadruped_study.py, run_passive_extras.py and build_milestone_folders.py.
"""Reproducible front-only CAD locomotion study, with real MuJoCo measurements.

Run from repository root with PYTHONPATH=.sim-deps;. on Windows. Output is
resumable only with identical model/profile/study inputs; no synthetic results.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from me193.sim.cad_gaits import make_cad_sine
from me193.sim.paddle import make_paddle_gait, FRICTION_SCENARIOS, speed_bounds
from me193.sim.runner import run_trial
from me193.sim.optimize import optimize, plot_study


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n', encoding='utf-8')


def contact_names(model, profile):
    """Explicit profile wins; otherwise discover uniquely named limb foot pads."""
    if 'foot_geoms' in profile:
        return profile['foot_geoms']
    names = [g.get('name', '') for g in ET.parse(model).iter('geom')]
    result = {}
    for leg in ('fl', 'fr', 'rl', 'rr'):
        matches = [n for n in names if n.startswith(leg+'_') and ('foot' in n or 'pad' in n)]
        if len(matches) != 1:
            raise ValueError(f'Provide profile.foot_geoms for {leg}; found {matches}')
        result[leg] = matches[0]
    return result


def score(metrics, speed_metric='speed_m_s'):
    return metrics[speed_metric] - (1. if metrics['fallen'] else 0.) - abs(metrics['lateral_displacement_m'])*.1


def trial(gait, path, model, duration, settle, friction, video=False):
    path = Path(path)
    if (path/'metrics.json').exists() and (not video or (path/'gait.mp4').exists()):
        print('Reusing completed trial:', path, flush=True)
        return json.loads((path/'metrics.json').read_text())
    print('Running trial:', path, flush=True)
    return run_trial(gait, model, duration=duration, settle=settle,
        record_dir=path, video=video, pad_friction=friction, paddle_slew_rad_s=1.)


def posed_paddle(profile, parameters, mode):
    parameters=dict(parameters)
    posed=copy.deepcopy(profile)
    rear=None
    if 'front_hip_offset' in parameters:
        for leg in ('fl','fr'):
            posed['joints'][leg+'_hip']['neutral_rad']=parameters['front_hip_offset']
            posed['joints'][leg+'_knee']['neutral_rad']=parameters['front_knee_offset']
        rear={leg+'_'+part:parameters['rear_'+part+'_pose'] for leg in ('rl','rr') for part in ('hip','knee')}
        parameters={key:value for key,value in parameters.items() if key in ('frequency_hz','stroke_rad','lift_rad','duty_factor')}
    return make_paddle_gait(posed,parameters,mode=mode,rear_pose=rear)


def verify_top_three(out, model, profile):
    if (out/'summary.json').exists():
        summary=json.loads((out/'summary.json').read_text())
    else:
        screen=json.loads((out/'screening.json').read_text())['selected']
        manifest=json.loads((out/'manifest.json').read_text())
        if len(list((out/'optimization').glob('*.json'))) != 3*len(manifest['seeds']):
            raise ValueError('Finish all optimization runs before ranking candidates')
        summary={'selected_mode':screen['mode'],'selected_contact_scenario':screen['scenario'],
                 'winner_long':{'pad_friction':screen['metrics']['pad_friction']}}
    pool=[]
    for path in (out/'optimization').glob('*.json'):
        run=json.loads(path.read_text())
        for entry in run['history']:
            if not entry['fallen']:
                pool.append({'method':run['method'],'seed':run['seed'],**entry})
    pool.sort(key=lambda entry:entry['score'],reverse=True)
    selected=[];seen=set()
    for entry in pool:
        identity=json.dumps(entry['parameters'],sort_keys=True)
        if identity in seen:continue
        seen.add(identity);selected.append(entry)
        if len(selected)==3:break
    friction=summary['winner_long']['pad_friction'];verified=[]
    for rank,entry in enumerate(selected,1):
        gait=posed_paddle(profile,entry['parameters'],summary['selected_mode'])
        name=f"rank_{rank}_{entry['method']}_{entry['seed']}_{entry['iteration']}"
        thirty=trial(gait,out/'top3'/name/'30s',model,30.,3.,friction)
        sixty=trial(gait,out/'top3'/name/'60s',model,60.,5.,friction)
        eligible=all(not m['fallen'] and m['speed_m_s']>0 and m['phase_aligned_speed_m_s']>0 and m['phase_aligned_base_speed_m_s']>0 for m in (thirty,sixty))
        verified.append({'training':entry,'gait':gait,'thirty_seconds':thirty,'sixty_seconds':sixty,'positive_upright_both_windows':eligible})
    good=[entry for entry in verified if entry['positive_upright_both_windows']]
    winner=max(good,key=lambda entry:entry['sixty_seconds']['phase_aligned_base_speed_m_s']) if good else None
    write(out/'top3'/'comparison.json',{'candidate_selection':'Top three unique upright penalized training scores across every evaluation',
        'matched_environment':friction,'candidates':verified,'winner':winner,
        'selection_metric':'60s phase-aligned base speed, gated by positive COM/base and upright at both30/60s'})
    if winner:
        gait=winner['gait'];gait['id']='cad-paddle-sustained';gait['name']='CAD front paddle · sustained candidate'
        gait['metadata']={'hardware_validated':False,'sustained_simulation_verified':True,
            'verification_seconds':[30,60],'phase_aligned_base_speed_m_s':winner['sixty_seconds']['phase_aligned_base_speed_m_s'],
            'whole_body_speed_m_s':winner['sixty_seconds']['speed_m_s'],'contact_scenario':summary['selected_contact_scenario'],
            'servo_bus_voltage_v':6,'paddle_slew_rad_s':1.}
        write('gaits/cad/optimized-sustained.json',gait)
        write(out/'top3'/'verified_gait.json',gait)
    print('Top-three verified winner:',None if winner is None else winner['sixty_seconds']['phase_aligned_base_speed_m_s'],flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', default='models/cad/robot.xml')
    parser.add_argument('--profile', default='models/cad/profile.json')
    parser.add_argument('--out', default='artifacts/cad_runs')
    parser.add_argument('--iterations', type=int, default=12)
    parser.add_argument('--seeds', type=int, nargs='+', default=[0,1,2])
    parser.add_argument('--duration', type=float, default=5.)
    parser.add_argument('--settle', type=float, default=1.)
    parser.add_argument('--verify-duration', type=float, default=10.)
    parser.add_argument('--no-video', action='store_true')
    parser.add_argument('--scenario', choices=tuple(FRICTION_SCENARIOS), help='Force this contact scenario rather than select from screening')
    parser.add_argument('--posture-search', action='store_true', help='Also tune front contact angles and constant rear support pose')
    parser.add_argument('--publish-dir', default='gaits/cad')
    parser.add_argument('--sustained-only', action='store_true', help='Add 30s verification of an existing study winner, with 3s settling')
    parser.add_argument('--speed-metric', default='speed_m_s', choices=('speed_m_s','phase_aligned_speed_m_s','phase_aligned_base_speed_m_s'))
    parser.add_argument('--verify-top3', action='store_true', help='Compare the top three unique training candidates over matched30/60s trials')
    args = parser.parse_args()
    if args.iterations < 1 or not args.seeds:
        parser.error('Provide a positive evaluation budget and at least one seed')
    model, out = Path(args.model), Path(args.out)
    if args.verify_top3:
        verify_top_three(out,model,json.loads(Path(args.profile).read_text()))
        return
    if args.sustained_only:
        summary=json.loads((out/'summary.json').read_text())
        winner=json.loads((out/'best_gait.json').read_text())
        friction=summary['winner_long']['pad_friction']
        summary['sustained']=trial(winner,out/'sustained',model,30.,3.,friction)
        write(out/'summary.json',summary)
        print(json.dumps(summary['sustained'],indent=2),flush=True)
        return
    profile = json.loads(Path(args.profile).read_text())
    feet = contact_names(model, profile)
    if set(feet) != {'fl','fr','rl','rr'}:
        raise ValueError('foot_geoms must map fl/fr/rl/rr to contact geometry names')
    manifest = {'model_id':profile['model_id'], 'model_sha256':hashlib.sha256(model.read_bytes()).hexdigest(),
        'profile_sha256':hashlib.sha256(Path(args.profile).read_bytes()).hexdigest(),
        'study_version':1, 'seeds':args.seeds,'iterations_per_method_seed':args.iterations,
        'training_duration_s':args.duration,'settle_s':args.settle,
        'verification_duration_s':args.verify_duration,'paddle_slew_rad_s':1.,
        'servo_bus_voltage_v':6,'hardware_validated':False,
        'friction_values':'Exploratory, not measured; pad priority overrides floor mixing'}
    if args.scenario or args.posture_search:
        manifest.update(forced_contact_scenario=args.scenario,posture_search=args.posture_search)
    if args.speed_metric != 'speed_m_s':
        manifest['optimization_speed_metric']=args.speed_metric
    out.mkdir(parents=True, exist_ok=True)
    if (out/'manifest.json').exists() and json.loads((out/'manifest.json').read_text()) != manifest:
        raise ValueError('Existing study has different inputs; select a new output directory')
    write(out/'manifest.json', manifest)
    scenarios = {name:{feet[leg]:values['front' if leg in ('fl','fr') else 'rear']
        for leg in feet} for name,values in FRICTION_SCENARIOS.items()}
    baseline = make_cad_sine(profile)
    trial(baseline,out/'baseline',model,args.duration,args.settle,scenarios['equal_contact'])
    screens = []
    for mode in ('alternating','synchronized'):
        for scenario, friction in scenarios.items():
            gait = make_paddle_gait(profile, mode=mode)
            metrics = trial(gait,out/'screens'/f'{mode}_{scenario}',model,args.duration,args.settle,friction)
            screens.append({'mode':mode,'scenario':scenario,'metrics':metrics,'score':score(metrics,args.speed_metric)})
    selected = max(screens,key=lambda x:x['score'])
    mode, scenario = selected['mode'], selected['scenario']
    if args.scenario:
        selected=max((item for item in screens if item['scenario']==args.scenario),key=lambda x:x['score'])
        mode,scenario=selected['mode'],args.scenario
    friction = scenarios[scenario]
    write(out/'screening.json', {'trials':screens,'selected':selected,
        'selection_note':('Contact scenario forced by CLI; mode selected on short screening score.' if args.scenario else 'Mode/contact scenario selected on short screening score.')+' Friction is assumed and reported, not identified.'})
    def factory(parameters):
        return posed_paddle(profile,parameters,mode)
    bounds = (('frequency_hz','stroke_rad','lift_rad','duty_factor'),
              [.2,.15,.1,.45],[.8,.65,.7,.75])
    if args.posture_search:
        bounds=(bounds[0]+('front_hip_offset','front_knee_offset','rear_hip_pose','rear_knee_pose'),
                bounds[1]+[-.15,-.25,-.3,-.3],bounds[2]+[.25,.35,.3,.3])
    results = []
    for method in ('random','hillclimb','cem'):
        for seed in args.seeds:
            destination = out/'optimization'/f'{method}_{seed}.json'
            if destination.exists():
                result=json.loads(destination.read_text())
                print('Reusing',destination,flush=True)
            else:
                print(f'Optimizing {method}, seed {seed}, {args.iterations} evaluations',flush=True)
                result=optimize(method,args.iterations,seed,model_path=model,duration=args.duration,
                    gait_factory=factory,parameter_bounds=bounds,
                    speed_metric=args.speed_metric,
                    trial_options={'settle':args.settle,'pad_friction':friction,'paddle_slew_rad_s':1.})
                write(destination,result)
            results.append(result)
    plot_study(results,out/'optimization',args.iterations)
    winning_run = max(results,key=lambda r:r['best']['score'])
    winner=copy.deepcopy(winning_run['best']['gait'])
    winner['id']='cad-paddle-sliding' if args.posture_search and scenario=='rear_sliding' else 'cad-paddle-optimized'
    winner['name']='CAD front paddle · optimized candidate'
    winner['metadata']={'hardware_validated':False,'training_method':winning_run['method'],
        'training_seed':winning_run['seed'],'contact_scenario':scenario,
        'motor_bus_voltage_v':6,'paddle_slew_rad_s':1.,'commanded_speed_bounds_rad_s':speed_bounds(winner)}
    # Verification duration is not used during optimization or winner selection.
    base_long=trial(baseline,out/'baseline_long',model,args.verify_duration,args.settle,
                    scenarios['equal_contact'],not args.no_video)
    # Matched-contact baseline separates gait change from contact-assumption change.
    base_matched=trial(baseline,out/'baseline_matched_contact',model,args.verify_duration,args.settle,friction)
    best_long=trial(winner,out/'best_long',model,args.verify_duration,args.settle,friction,not args.no_video)
    sustained=trial(winner,out/'sustained',model,30.,3.,friction)
    for environment in ('wind','obstacles'):
        folder=out/environment
        if not (folder/'metrics.json').exists():
            print('Exploratory environment:',environment,flush=True)
            run_trial(winner,model,duration=args.verify_duration,settle=args.settle,
                record_dir=folder,environment=environment,pad_friction=friction)
    damaged=out/'damaged_front_knee'
    if not (damaged/'metrics.json').exists():
        run_trial(winner,model,duration=args.verify_duration,settle=args.settle,
            record_dir=damaged,disabled_motor='fl_knee',pad_friction=friction)
    summary={'manifest':manifest,'selected_mode':mode,'selected_contact_scenario':scenario,
        'training_winner':{'method':winning_run['method'],'seed':winning_run['seed'],**winning_run['best']},
        'baseline_long':base_long,'baseline_matched_contact':base_matched,'winner_long':best_long,
        'sustained':sustained,
        'positive_upright_long_motion':bool(best_long['speed_m_s']>0 and not best_long['fallen']),
        'interpretation':'Simulation candidate only. Longer deterministic verification is not independent hardware validation. Negative speed is retained as measured; no successful-locomotion claim is implied.',
        'outputs':{'learning_curves':'optimization/learning_curves.png','video':'best_long/gait.mp4' if not args.no_video else None,
                   'telemetry':'best_long/telemetry.csv','centroid':'best_long/centroid.png'}}
    write(out/'summary.json',summary)
    write(out/'best_gait.json',winner)
    publish=Path(args.publish_dir)
    write(publish/'sinusoidal-front.json',baseline)
    for paddle_mode in ('alternating','synchronized'):
        write(publish/f'paddle-{paddle_mode}.json',make_paddle_gait(profile,mode=paddle_mode))
    write(publish/'optimized-paddle.json',winner)
    print(json.dumps({'speed_m_s':best_long['speed_m_s'],'speed_cm_s':best_long['speed_cm_s'],
        'fallen':best_long['fallen'],'summary':str(out/'summary.json')},indent=2),flush=True)


if __name__=='__main__':
    main()

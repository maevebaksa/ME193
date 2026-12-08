"""Forward reserve revision2: continuous feasibility shaping; unchanged motor/lift gates."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse,hashlib,json,math,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from me193.sim.quadruped import make_quadruped_gait

OUT=ROOT/'artifacts/cad_motor_reserve_v1/forward/formal_v2'
BOUNDS={
 'frequency_hz':(.10,.55),'stroke_m':(.008,.08),'lift_m':(.01,.05),
 'duty_factor':(.76,.9),'front_x_m':(.12,.22),'rear_x_m':(-.23,-.12),
 'stance_z_m':(-.23,-.18),'rear_stroke_scale':(.7,1.25),
 'weight_shift_x_m':(0.,.06),'weight_shift_roll_rad':(0.,.10),
 'weight_shift_lead_cycles':(-.04,.12),'arm_angle':(-.6,0.),
 'left_stroke_scale':(.94,1.06),
 'rear_phase_cycles':(0.,.5),
}
DEFAULTS=dict(frequency_hz=.25,stroke_m=.025,lift_m=.018,duty_factor=.85,
 pattern='crawl',front_x_m=.14,rear_x_m=-.16,stance_z_m=-.21,
 rear_stroke_scale=1.,weight_shift_x_m=.015,weight_shift_roll_rad=.02,
 weight_shift_lead_cycles=.03,arm_angle=-.3,left_stroke_scale=1.,stance_profile='smoothstep')

def make_gait(profile,parameters):
 parameters=dict(parameters);angle=parameters.pop('arm_angle')
 if 'rear_phase_cycles' in parameters:
  phase=parameters.pop('rear_phase_cycles');parameters['phase_offsets']={'fl':0.,'fr':.5,'rr':phase,'rl':(.5+phase)%1}
 gait=make_quadruped_gait(profile,**parameters,arm_pose={'arm_l':angle,'arm_r':angle},command_margin_rad=.04)
 gait['id']='research-reserve-forward';gait['metadata'].update(research_only=True,allow_turning=False,target_slew_rad_s=5.,torque_reserve_study=True)
 return gait

def posture_specs():
 """Independent postures/coordination; no timing-scaled old winner is assumed feasible."""
 specs=[]
 for family,duty in [('crawl',.85),('trot',.70)]:
  for front,rear,z in [(.12,-.14,-.21),(.14,-.16,-.22),(.16,-.18,-.21)]:
   for arm in (0.,-.6):
    specs.append(dict(DEFAULTS,pattern=family,duty_factor=duty,front_x_m=front,rear_x_m=rear,stance_z_m=z,arm_angle=arm))
 return specs

def study_definition(profile,seeds,budget):
 return dict(status='scaffold_waiting_shared_observer_contract',model_id=profile['model_id'],methods=['random','hillclimb'],seeds=seeds,
  physics_evaluations_per_method_seed=budget,posture_screens_separate=12,bounds=BOUNDS,
  objective='Fastest signed whole-body COM forward speed among strictly feasible candidates',
  preliminary_hard_gates={'raw_PD_to_speed_envelope_max':.8,'per_joint_tracking_RMS_deg_max':3.,'per_joint_tracking_peak_deg_max':6.,
   'all_ten_actuators':True,'all_postsettle_physics_samples':True,'all_foot_lift':True,'no_fall':True,'no_inversion':True,'no_nonfoot_ground_contact':True},
  no_silent_relaxation=True,physics_started=False,
  plan='Screen compact upright postures and crawl/trot; select common best feasibility seed, then equal-budget independent random and adaptive hill searches. Rejected IK proposals do not count as physics calls. Long qualified finalists require30/60s held-out replay.',
  pending='Shared observer API, exact raw PD reference/target definition, reserve denominator handling and recorded result schema must be frozen before physics.')

def assess(metrics):
 reserve=metrics['stability']['motor_reserve'];dx=metrics['forward_displacement_m'];dy=metrics['lateral_displacement_m']
 gates=dict(reserve['gates'],no_fall=not metrics['fallen'],no_inversion=metrics['feet_never_inverted'],
  foot_lift=metrics['foot_lift']['all_feet_lift'],enough_cycles=metrics['foot_lift']['complete_cycles']>=3,
  no_nonfoot_contact=metrics['stability']['nonfoot_ground_contact_steps']==0,joint_margin=metrics['minimum_joint_limit_margin_rad']>=.03,
  forward=metrics['speed_m_s']>0 and metrics['phase_aligned_base_speed_m_s']>0,
  heading=abs(metrics['final_heading_change_deg'])<=15 and metrics['maximum_heading_error_deg']<=20,
  lateral=abs(dy)<=max(.02,.2*max(0,dx)),body_tilt=metrics['maximum_body_tilt_deg']<=10)
 valid=all(gates.values())
 lift_fractions=[v['cycle_fraction'] for v in metrics['foot_lift']['legs'].values()]
 penalties=dict(reserve=3*math.log1p(max(0,reserve['peak_utilization']/.8-1)),rms=max(0,reserve['rms_tracking_deg']/3-1),
  peak=max(0,reserve['peak_tracking_deg']/6-1),lift=2*float(np.mean([max(0,.9-v)/.9 for v in lift_fractions])),
  fall=10*int(metrics['fallen']),inversion=10*int(not metrics['feet_never_inverted']),contact=5*int(not gates['no_nonfoot_contact']),
  margin=max(0,.03-metrics['minimum_joint_limit_margin_rad'])/.03,direction=sum(not gates[k] for k in ('forward','heading','lateral')))
 # Smooth progress signals only: cannot replace the full per-cycle hard lift gate.
 penalties['clearance_shortfall']=.5*float(np.mean([min(2.,max(0.,(.002-v['maximum_clearance_m'])/.002)) for v in metrics['foot_lift']['legs'].values()]))
 penalties['unloading_shortfall']=.5*float(np.mean([max(0.,.05-v['unloaded_motion_steps']/max(1,v['motion_steps']))/.05 for v in metrics['foot_contact'].values()]))
 penalties['body_tilt']=max(0.,metrics['maximum_body_tilt_deg']/10-1)
 return dict(valid=valid,gates=gates,score=100+metrics['speed_m_s'] if valid else -1-sum(penalties.values()),penalties=penalties)

def run_search(args,profile,out):
 import copy
 from me193.sim.motor_reserve import ReserveObserver
 from me193.sim.runner import run_trial
 model_dir=ROOT/args.model_dir;model=model_dir/'robot.xml'
 def write(path,data):path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8')
 sources=[Path(__file__),ROOT/'me193/sim/motor_reserve.py',ROOT/'me193/sim/stability.py',ROOT/'me193/sim/runner.py',ROOT/'me193/sim/clearance.py',ROOT/'me193/sim/quadruped.py',ROOT/'me193/cad/kinematics.py',ROOT/'me193/shared.py',ROOT/'me193/trajectory.py',model,model_dir/'profile.json']
 manifest=study_definition(profile,args.seeds,args.budget)
 manifest.update(status='frozen_observer_contract',physics_started=True,pending=None,control_interval_s=.02,settle_s=5.,
  window='5s settle + max(8s,4 nominal cycles) +0.02s',raw_PD_reference='Held slew-limited position command; denominator minimum of achieved-speed and mean target-speed estimated6V envelope',
  source_hashes={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
 manifest['protocol_revision']=2
 manifest['feasibility_shaping']={'clearance_deficit_target_m':.002,'clearance_weight':.5,'clearance_normalized_cap':2.,'unloaded_step_fraction_target':.05,'unloaded_weight':.5,'note':'Continuous deficits only improve infeasible ranking. No hard motor or per-cycle lift gate relaxed; explicit max10degtilt added.'}
 manifest=json.loads(json.dumps(manifest))
 if (out/'reuse_manifest.json').exists():manifest['reused_screen_provenance_sha256']=hashlib.sha256((out/'reuse_manifest.json').read_bytes()).hexdigest()
 if (out/'warm_contenders.json').exists():manifest['additional_warm_contenders_sha256']=hashlib.sha256((out/'warm_contenders.json').read_bytes()).hexdigest()
 manifest_path=out/'manifest.json'
 if manifest_path.exists() and json.loads(manifest_path.read_text())!=manifest:raise ValueError('Frozen inputs changed; choose fresh output')
 write(manifest_path,manifest)
 for source in sources:
  target=out/'sources'/source.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(source.read_bytes())
 def evaluate(parameters,path,duration=None,record=False):
  if path.exists():
   saved=json.loads(path.read_text());assert saved['parameters']==parameters;return saved
  try:gait=make_gait(profile,parameters)
  except ValueError as error:
   result=dict(parameters=parameters,invalid_ik=True,error=str(error));write(path,result);return result
  duration=duration or 5+max(8,4/parameters['frequency_hz'])+.02
  observer=ReserveObserver(settle_s=5,control_interval_s=.02)
  saved_trial=path.parent/path.stem
  if record and (saved_trial/'metrics.json').exists():
   assert json.loads((saved_trial/'gait.json').read_text())==gait
   metrics=json.loads((saved_trial/'metrics.json').read_text())
  else:metrics=run_trial(gait,model,duration=duration,settle=5,control_interval_s=.02,paddle_slew_rad_s=5.,initial_sole_clearance_m=.003,
   observer=observer,record_dir=saved_trial if record else None)
  result=dict(parameters=parameters,gait=gait,metrics=metrics,invalid_ik=False,duration_s=duration,**assess(metrics));write(path,result)
  r=metrics['stability']['motor_reserve'];print(path.stem,'cm/s',round(metrics['speed_m_s']*100,3),'valid',result['valid'],'util',round(r['peak_utilization'],3),'RMS',round(r['rms_tracking_deg'],3),'peak',round(r['peak_tracking_deg'],3),flush=True)
  return result
 baseline=evaluate(DEFAULTS,out/'baseline.json',record=True)
 if args.baseline_only:return
 screens=[baseline]+[evaluate(p,out/'screens'/f'pose_{i:02d}.json') for i,p in enumerate(posture_specs())]
 observed=[r for r in screens if not r['invalid_ik']]
 if (out/'warm_contenders.json').exists():observed+=json.loads((out/'warm_contenders.json').read_text())
 warm=max(observed,key=lambda r:r['score']);write(out/'selected_warm_start.json',warm)
 if args.screen_only:return
 bounds=copy.deepcopy(BOUNDS)
 if warm['parameters']['pattern']=='trot':bounds['duty_factor']=(.55,.8)
 warm=copy.deepcopy(warm);warm['parameters'].setdefault('rear_phase_cycles',0. if warm['parameters']['pattern']=='trot' else .25)
 names=list(bounds);low=np.array([bounds[n][0] for n in names]);high=np.array([bounds[n][1] for n in names]);span=high-low
 runs={}
 for method in ('random','hillclimb'):
  for seed in args.seeds:runs[f'{method}_{seed}']=dict(method=method,seed=seed,rng=np.random.default_rng(seed),best=warm,attempts=0,records=[],history=[],sigma=.10)
 for iteration in range(args.budget):
  for name,state in runs.items():
   for retry in range(1000):
    attempt=state['attempts'];state['attempts']+=1
    raw=state['rng'].uniform(low,high) if state['method']=='random' else state['rng'].normal([state['best']['parameters'][n] for n in names],span*state['sigma'])
    values=np.clip(raw,low,high);p=dict(warm['parameters']);p.update(zip(names,map(float,values)))
    result=evaluate(p,out/name/f'proposal_{attempt:04d}.json')
    if result['invalid_ik']:continue
    before=state['best']['score'];state['records'].append(result)
    if result['score']>before:state['best']=result
    if state['method']=='hillclimb':state['sigma']=float(np.clip(state['sigma']*(1.1 if result['score']>before else .9),.02,.2))
    state['history'].append(dict(iteration=iteration+1,proposal_index=attempt,score=result['score'],valid=result['valid'],best_score=state['best']['score'],best_qualified_speed_m_s=state['best']['metrics']['speed_m_s'] if state['best']['valid'] else None))
    write(out/name/'checkpoint.json',dict(history=state['history'],rng_state=state['rng'].bit_generator.state,best=state['best'],attempts=state['attempts'],sigma=state['sigma']))
    allrows=observed+[r for run in runs.values() for r in run['records']];qualified=[r for r in allrows if r['valid']]
    write(out/'progress.json',dict(optimizer_physics=sum(len(s['records']) for s in runs.values()),invalid_proposals=sum(s['attempts']-len(s['records']) for s in runs.values()),best_qualified=max(qualified,key=lambda r:r['score']) if qualified else None,best_feasibility=max(allrows,key=lambda r:r['score']),counts={n:len(s['records']) for n,s in runs.items()}))
    break
   else:raise RuntimeError('1000 IK rejections; no physical trial possible')
 candidates=sorted([r for r in observed+[v for s in runs.values() for v in s['records']] if r['valid']],key=lambda r:r['metrics']['speed_m_s'],reverse=True)
 write(out/'complete.json',dict(complete=True,optimizer_physics=sum(len(s['records']) for s in runs.values()),warm_observations=len(observed),warm_observations_reused=(out/'reuse_manifest.json').exists(),qualified_candidates=candidates[:6],runs={n:dict(history=s['history'],best=s['best']) for n,s in runs.items()}))
 if args.verify and candidates:
  chosen=candidates[0]
  for duration in (30,60):evaluate(chosen['parameters'],out/'verification'/f'best_{duration}s.json',duration=duration,record=True)

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--model-dir',default='models/cad_mass_v5');p.add_argument('--out',default=str(OUT.relative_to(ROOT)))
 p.add_argument('--seeds',type=int,nargs='+',default=[19401,19402]);p.add_argument('--budget',type=int,default=16);p.add_argument('--dry-check',action='store_true')
 p.add_argument('--baseline-only',action='store_true');p.add_argument('--screen-only',action='store_true');p.add_argument('--verify',action='store_true');args=p.parse_args()
 profile_path=ROOT/args.model_dir/'profile.json';profile=json.loads(profile_path.read_text())
 out=(ROOT/args.out).resolve()
 if not out.is_relative_to(ROOT):raise ValueError('Study output must remain in repository')
 out.mkdir(parents=True,exist_ok=True);records=[]
 if not args.dry_check:return run_search(args,profile,out)
 for index,parameters in enumerate(posture_specs()):
  try:
   gait=make_gait(profile,parameters);records.append(dict(index=index,parameters=parameters,ik_valid=True,frame_count=len(gait['trajectory']['frames'])))
  except ValueError as error:records.append(dict(index=index,parameters=parameters,ik_valid=False,error=str(error)))
 result=study_definition(profile,args.seeds,args.budget);result['posture_checks']=records;result['source_sha256']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (Path(__file__),profile_path,ROOT/'me193/sim/quadruped.py')}
 (out/'scaffold.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
 print(json.dumps({'physics_started':False,'IK_valid_postures':sum(r['ik_valid'] for r in records),'postures':len(records)}))

if __name__=='__main__':main()

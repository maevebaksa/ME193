"""Corrected-physics assignment comparisons; actual runs, never legacy traces."""
import argparse,copy,hashlib,json,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from me193.sim.runner import run_trial
from me193.sim.optimize import optimize
from me193.sim.quadruped import make_quadruped_gait
from me193.shared import validate_gait

OUT=Path('artifacts/cad_passive_extras')
MODEL='models/cad_passive/robot.xml'
FRICTION={leg+'_foot':[.8,.005,.0001] for leg in ('fl','fr','rl','rr')}

def v4_multiobjective(gait,profile,slew,parameter_source):
    from scripts.run_lift_screen import qualifies
    from scripts.build_milestone_folders import qualifies_real_lift
    parameters=json.loads(Path(parameter_source).read_text())['parameters']
    rebuilt=make_quadruped_gait(profile,**parameters)
    if any(rebuilt.get(k)!=gait.get(k) for k in ('frequency_hz','joints','trajectory')):
        raise ValueError('Frozen parameter source does not reproduce finalist commands')
    names=('frequency_hz','stroke_m','lift_m','duty_factor')
    center=np.array([parameters[n] for n in names]);low=center*.9;high=center*1.1
    low[3]=max(.75 if parameters['pattern']=='crawl' else .35,low[3]);high[3]=min(.92,high[3])
    high[0]=min(1.5,high[0]);high[1]=min(.16,high[1]);high[2]=min(.08,high[2])
    comparison=[]
    for label,ew,iw in [('speed',0.,0.),('energy_impact',.002,.00001)]:
        rng=np.random.default_rng(4);best=None;records=[];valid=0;attempt=0
        while valid<8 and attempt<200:
            x=center.copy() if attempt==0 else np.clip((best['vector'] if best else center)+rng.normal(0,.2,4)*(high-low),low,high)
            p=copy.deepcopy(parameters);p.update(dict(zip(names,map(float,x))));attempt+=1
            try:
                candidate=make_quadruped_gait(profile,**p);candidate['metadata']['target_slew_rad_s']=slew
                m=run_trial(candidate,MODEL,duration=18,settle=3,pad_friction=FRICTION,paddle_slew_rad_s=slew,initial_sole_clearance_m=.003)
            except ValueError as error:
                records.append(dict(attempt=attempt,parameters=p,invalid=True,error=str(error)));continue
            valid+=1;qualified=qualifies(m) and qualifies_real_lift(m)
            score=m['speed_m_s']-ew*m['absolute_mechanical_work_J']/m['measured_interval_s']-iw*m['peak_ground_contact_force_N'] if qualified else None
            row=dict(attempt=attempt,physics_evaluation=valid,parameters=p,qualified=qualified,score=score,metrics=m,gait=candidate)
            records.append(row)
            if qualified and (best is None or score>best['score']):best=dict(row,vector=x)
        if valid!=8:raise RuntimeError('Unable to complete matched eight-physics-evaluation budget')
        result=dict(method='hillclimb',seed=4,physics_evaluations=valid,proposals=attempt,history=records,objective=dict(speed_metric='signed_COM_m_s',energy_weight=ew,impact_weight=iw,hard_qualification='all-foot lift, direction, margins, upright, no inversion'),bounds=dict(zip(names,zip(low.tolist(),high.tolist()))),fixed_parameters={k:v for k,v in parameters.items() if k not in names})
        save(OUT/f'multiobjective_{label}.json',result)
        if best:
            m=run_trial(best['gait'],MODEL,duration=30,settle=5,pad_friction=FRICTION,paddle_slew_rad_s=slew,initial_sole_clearance_m=.003,record_dir=OUT/f'multiobjective_{label}')
            comparison.append(dict(objective=label,metrics=m,weights=result['objective'],qualified_verification=qualifies(m) and qualifies_real_lift(m)))
        print('multiobjective',label,'qualified candidates',sum(bool(r.get('qualified')) for r in records),flush=True)
    return comparison

def save(path,value):
    path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')

def main():
    global OUT,MODEL
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study',default='artifacts/cad_quadruped_passive')
    parser.add_argument('--model-dir',default='models/cad_passive')
    parser.add_argument('--out',default=str(OUT))
    parser.add_argument('--parameter-source',help='V4 finalist source JSON containing exact generator parameters')
    args=parser.parse_args();OUT=Path(args.out);MODEL=str(Path(args.model_dir)/'robot.xml')
    OUT.mkdir(exist_ok=True)
    gait_path=Path(args.study)/'finalist.json';profile_path=Path(args.model_dir)/'profile.json'
    gait=json.loads(gait_path.read_text());profile=json.loads(profile_path.read_text())
    v4=profile['model_id']=='me193-cad-clearance-v4'
    if v4 and not args.parameter_source:raise ValueError('V4 extras require frozen finalist parameter source')
    slew=float(gait.get('metadata',{}).get('target_slew_rad_s',1.))
    provenance={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (gait_path,profile_path,Path(MODEL))}
    manifest=OUT/'inputs.json'
    if manifest.exists() and json.loads(manifest.read_text())!=provenance:raise ValueError('Input model/gait changed; use a fresh output directory')
    save(manifest,provenance)
    if v4:
        import shutil
        sources=OUT/'sources';sources.mkdir(exist_ok=True)
        for source in (Path(__file__),Path('me193/sim/runner.py'),Path('me193/sim/clearance.py'),Path('me193/sim/quadruped.py'),Path(args.parameter_source)):
            target=sources/source.name
            if target.exists() and target.read_bytes()!=source.read_bytes():raise ValueError('Extra-study source changed; use a new output directory')
            shutil.copy2(source,target)
    rows=[]
    for label,options in [('wind',{'environment':'wind'}),('obstacle',{'environment':'obstacles'}),('disabled_fl_knee',{'disabled_motor':'fl_knee'})]:
        folder=OUT/label
        if (folder/'metrics.json').exists():
            metrics=json.loads((folder/'metrics.json').read_text())
        else:
            # Discard only incomplete media from an interrupted optional render.
            for partial in [folder/'gait.mp4',*folder.glob('frame_*.png')]:
                if partial.exists():partial.unlink()
            metrics=run_trial(gait,MODEL,duration=30,settle=5,pad_friction=FRICTION,paddle_slew_rad_s=slew,initial_sole_clearance_m=.003 if v4 else None,record_dir=folder,video=False,**options)
        rows.append(dict(case=label,metrics=metrics));print(label,metrics['speed_cm_s'],metrics['fallen'],flush=True)
    # A hand-coded, all-four-leg sinusoid is a distinct comparison, not the IK gait.
    sine=copy.deepcopy(gait);sine.pop('trajectory');sine['id']='passive-four-leg-sine';sine['name']='Hand-coded four-leg sinusoid'
    sine['frequency_hz']=.3;sine['metadata']={'pattern':'sinusoidal_four_leg','hardware_validated':False,'passive_feet':True}
    phases={'fl':0.,'rr':math.pi/2,'fr':math.pi,'rl':3*math.pi/2}
    for name,p in sine['joints'].items():
        if name.startswith('arm'):p['amplitude_rad']=0.;continue
        p['amplitude_rad']=min(.10,p['amplitude_rad']);p['phase_rad']=phases[name[:2]]+(math.pi/2 if name.endswith('knee') else 0.)
        if v4:
            limit=profile['joints'][name];p['offset_rad']=max(limit['min_rad']+.04,min(limit['max_rad']-.04,p['offset_rad']))
            p['amplitude_rad']=min(p['amplitude_rad'],p['offset_rad']-limit['min_rad']-.03,limit['max_rad']-p['offset_rad']-.03)
    sine=validate_gait(sine)
    metrics=run_trial(sine,MODEL,duration=30,settle=5,pad_friction=FRICTION,paddle_slew_rad_s=slew,initial_sole_clearance_m=.003 if v4 else None,record_dir=OUT/'sinusoidal',video=False)
    rows.append(dict(case='sinusoidal',metrics=metrics));save(OUT/'scenarios.json',rows)
    names=('frequency_hz','stroke_m','lift_m','duty_factor','front_x_m','rear_x_m')
    bounds=(names,np.array([.25,.025,.012,.76,.17,-.12]),np.array([.5,.06,.03,.86,.23,-.06]))
    comparison=v4_multiobjective(gait,profile,slew,args.parameter_source) if v4 else []
    for label,ew,iw in ([] if v4 else [('speed',0.,0.),('energy_impact',.002,.00001)]):
        result=optimize(method='hillclimb',iterations=8,seed=4,model_path=MODEL,duration=18,
            gait_factory=lambda p:make_quadruped_gait(profile,**p),parameter_bounds=bounds,
            trial_options={'settle':3,'pad_friction':FRICTION,'paddle_slew_rad_s':slew},speed_metric='phase_aligned_base_speed_m_s',
            invalid_candidates='record',energy_weight=ew,impact_weight=iw,heading_weight=.05,lateral_velocity_weight=1.)
        save(OUT/f'multiobjective_{label}.json',result)
        if result['best']:
            m=run_trial(result['best']['gait'],MODEL,duration=30,settle=5,pad_friction=FRICTION,paddle_slew_rad_s=slew,record_dir=OUT/f'multiobjective_{label}')
            comparison.append(dict(objective=label,metrics=m,weights=result['objective']))
        print('multiobjective',label,flush=True)
    save(OUT/'multiobjective_comparison.json',comparison)
    fig,axes=plt.subplots(1,3,figsize=(12,4))
    for ax,key,title in zip(axes,['speed_cm_s','absolute_mechanical_work_J','peak_ground_contact_force_N'],['COM speed (cm/s)','Absolute actuator work (J)','Peak ground force (N)']):
        ax.bar([r['objective'] for r in comparison],[r['metrics'][key] for r in comparison]);ax.set_title(title);ax.tick_params(axis='x',labelrotation=15)
    fig.suptitle('Matched 8-evaluation hill climbs, seed 4; 30 s verification');fig.tight_layout();fig.savefig(OUT/'multiobjective_comparison.png',dpi=160);plt.close(fig)
    (OUT/'README.md').write_text('''# Corrected passive-foot supplementary experiments

All runs use the model and exact input hashes in inputs.json, four passive feet, ten actuators, estimated all-foot friction 0.8 and 6 V motor limits. These are additional experiments, not the fastest-gait selection or hardware measurements.

The wind, obstacle and disabled-front-left-knee cases hold the selected gait fixed. Inspect actual centroid traces and video before claiming obstacle traversal: a box at x=0.5 m does not prove the robot encountered or crossed it. Failed or reversing cases still document a tested environment/damage scenario, not successful robustness.

The sinusoidal reference uses hand-coded hip/knee sinusoids on all four legs around the finalist's offsets. It is distinct from Cartesian pin-center IK and need not be fast or forward.

Multi-objective runs use the same 8-evaluation budget and seed. Score combines speed, heading/lateral penalties and, in the second run, absolute actuator work per second and peak contact force penalties. Compare all measured quantities; no improvement is assumed. Mechanical work is not electrical consumption. These small single-seed comparisons do not establish statistical superiority. The main study's three-seed curves provide the separate repeated-run evidence.
''',encoding='utf8')
    with (OUT/'README.md').open('a',encoding='utf8') as report:
        if v4:
            report.write('\nV4 override: all trials start with 3 mm actual sole clearance. The two matched hill climbs each run eight physics evaluations, including the frozen winner as their first evaluation, with seed4 and local ±10% frequency/stroke/lift/duty bounds clipped to generator limits. Stance, arm targets and phase coordination stay fixed. Invalid proposals are recorded separately and excluded from the physics budget. Only actual all-foot lift, direction, upright/no-inversion and ≥0.02 rad active-limit-margin candidates enter the leaderboard. V4 scores use signed COM speed minus the listed work-rate and peak-force penalties, without additional heading/lateral soft penalties. Thirty-second rechecks report qualification separately; no winner is invented if none qualifies.\n')
        report.write('\n## Measured outcomes\n\n| Case | COM cm/s | Fell | Final yaw degrees |\n|---|---:|---|---:|\n')
        for r in rows:
            m=r['metrics'];report.write(f"| {r['case']} | {m['speed_cm_s']:.4f} | {m['fallen']} | {m['final_heading_change_deg']:.3f} |\n")
        if len(comparison)==2 and comparison[0]['metrics']['speed_cm_s']==comparison[1]['metrics']['speed_cm_s']:
            report.write('\nBoth multi-objective searches selected the same candidate in this budget. No energy or impact improvement was found; the equal bars are real results, not missing data.\n')

if __name__=='__main__':main()

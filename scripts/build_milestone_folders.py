"""Curate portable, traceable Milestone 9/10 slide ingredients; never invent evidence."""

import csv

import hashlib

import json

import shutil
import tempfile

from pathlib import Path

import sys

import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]

ORIENTATION_REVIEW = ('REAR-FOOT ORIENTATION UNDER REVIEW: The rear feet appear inverted in the v2 video. '
    'The 2.510 cm/s figure is an existing simulation measurement, not a validated prediction for the physical robot. '
    'Presentation recommendations are provisional until the foot geometry/orientation is checked and any corrected model receives new long-duration verification. '
    'Original v2 telemetry and videos are preserved; do not relabel them as corrected-orientation results.')

sys.path.insert(0,str(ROOT))

R9=[(5,'Title page correct and complete'),(5,'Slides nicely formatted (e.g. consistent fonts/sizes, aligned images/text)'),(10,'posting some video of the simulated robot on discussion board (show screenshot, provide link)'),(10,'Screenshots of simulated robot'),(10,'robot moving (frames + link to video)'),(10,'Position of robot centroid determined and speed calculated'),(10,'Plotted motor angles/speed/torque as function of time.'),(10,'Mass/inertia properties included in URDF'),(10,'Contact/collision included in URDF'),(10,'Joint limits included in URDF'),(10,'Sinusoidal gait used'),(10,'Forward kinematics calculated'),(10,'Inverse kinematics used in motion planning'),(10,'Other locomotion patterns tried'),(10,'Other goals tried (e.g. jumping)'),(10,'Other environments tried (e.g. obstacles, wind)'),(10,'Post video of your simulated robot on your online portfolio (include screenshot and link)')]

R10=[(5,'Title page correct and complete'),(5,'Slides nicely formatted (e.g. consistent fonts/sizes, aligned images/text)'),(10,'robot moving (frames + link to video)'),(10,'Learning curve (best speed as function of iteration) – Random search'),(10,'Learning curve (best speed as function of iteration) – Hill climber'),(10,'Learning curve (best speed as function of iteration) – Other (e.g. GA, RL)'),(10,'Learning curve error bars show from multiple runs'),(10,'plots of motor speed/position/torques'),(10,'Multi-objective optimizations (maximize energy efficiency, minimize impact)'),(10,'Other goals tried (e.g. jumping, turning)'),(10,'Other environments tried (e.g. obstacles, wind)'),(10,'Other damage scenarios (e.g. motor disabled)'),(10,'post video of your optimized robot gait on your online portfolio (include screenshot and link)')]

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def text(path,value):path.parent.mkdir(parents=True,exist_ok=True);path.write_text(value,encoding='utf-8')

def slew_label(metrics):
    value=metrics.get('paddle_slew_rad_s')
    return 'not applied (pure joint-space sinusoid)' if value is None else f'{value:g} rad/s'

def assert_qualified(metrics,minimum_duration):
    passes=(metrics['duration_s']>=minimum_duration and not metrics['fallen']
        and metrics['speed_m_s']>0 and metrics['phase_aligned_base_speed_m_s']>0
        and abs(metrics['final_heading_change_deg'])<=15 and metrics['maximum_heading_error_deg']<=20
        and abs(metrics['lateral_displacement_m'])<=max(.02,.2*metrics['forward_displacement_m'])
        and metrics['minimum_joint_limit_margin_rad']>=.02)
    feet=metrics.get('foot_orientation',{})
    if len(feet)!=4 or any(f.get('initial_inverted',True) or f.get('inverted_steps',1)!=0 for f in feet.values()):passes=False
    if not passes:raise ValueError('Selected trial fails orientation/direction/joint-margin qualification')

def effective_friction(model_path,profile,metrics):
    xml=ET.parse(model_path).getroot();result={}
    for name in profile['foot_geoms'].values():
        override=(metrics.get('pad_friction') or {}).get(name)
        geom=xml.find(f".//geom[@name='{name}']")
        raw=geom.get('friction') if geom is not None else None
        if override is None and raw is None:raise ValueError('Missing explicit model friction for '+name)
        result[name]=override if override is not None else [float(value) for value in raw.split()]
    return result

def build_passive(args,number):
    out=ROOT/f'Milestone {number}';out.mkdir(parents=True,exist_ok=True)
    destination=out/'corrected_passive_feet'
    current=Path(tempfile.mkdtemp(prefix='.milestone_build_',dir=out))
    records=[]
    def copy(source,target):
        source=ROOT/source;destination=current/target
        if source.is_dir():
            for p in sorted(source.rglob('*')):
                if p.is_file():copy(p.relative_to(ROOT),Path(target)/p.relative_to(source))
        else:
            if not source.is_file():raise FileNotFoundError(source)
            destination.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,destination)
            records.append(dict(path=destination.relative_to(current).as_posix(),source=source.relative_to(ROOT).as_posix(),sha256=sha(destination),bytes=destination.stat().st_size))
    copy(args.model,'model')
    copy(Path(args.inspection)/'slide_assets','urdf_slides')
    copy(args.assumptions,'MODEL_ASSUMPTIONS.md')
    copy('configs/component_masses.json','model/component_masses.json')
    copy('docs/component-mass-sources.md','model/component-mass-sources.md')
    for source,target in [('mass_breakdown.png','images/component_mass_breakdown.png'),('mass_summary.json','model/mass_summary.json')]:
        if (ROOT/args.inspection/source).exists():copy(Path(args.inspection)/source,target)
    copy('docs/cad-mass-report.md','model/cad-mass-report.md')
    copy('artifacts/cad_inspection/cad_model_render.png','images/cad_appearance.png')
    for name in ('baseline_30s','baseline_60s'):
        copy(Path(args.study)/name,name)
    if args.verification:copy(args.verification,'selected_60s')
    if args.movie:copy(args.movie,'selected_movie')
    chosen=current/('selected_60s' if args.verification else 'baseline_60s')
    metrics=json.loads((chosen/'metrics.json').read_text());gait=json.loads((chosen/'gait.json').read_text())
    if args.orientation_verified:assert_qualified(metrics,60)
    if args.movie:
        filmed=json.loads((current/'selected_movie/gait.json').read_text())
        if any(filmed.get(key)!=gait.get(key) for key in ('model_id','frequency_hz','joints','trajectory')):
            raise ValueError('Selected movie and60s verification do not use the same commanded gait')
        filmed_metrics=json.loads((current/'selected_movie/metrics.json').read_text())
        if filmed_metrics['paddle_slew_rad_s']!=metrics['paddle_slew_rad_s']:
            raise ValueError('Selected movie and60s verification use different target-rate caps')
        if args.orientation_verified:assert_qualified(filmed_metrics,30)
    profile=json.loads((current/'model/profile.json').read_text())
    if args.orientation_verified and profile['model_id']=='me193-cad-passive-v2':raise ValueError('Inverted-foot v2 evidence cannot be promoted as orientation verified')
    foot_scan=profile.get('foot_stop_scan')
    if foot_scan:
        scan=Path(foot_scan.replace('\\','/'));copy(scan,'model/foot_clearance_scan.json')
        for solid in sorted((ROOT/scan.parent).glob('*.brep')):
            copy(solid.relative_to(ROOT),'model/clearance_proof/'+solid.name)
        check=Path('artifacts/cad_validation/cad_interference_verification.json')
        if (ROOT/check).exists():copy(check,'model/clearance_proof/independent_verification.json')
        figure=scan.parent/'cad_angular_limits.png'
        if (ROOT/figure).exists():copy(figure,'images/cad_angular_limits.png')
        import math
        rows=['# Passive foot-pin travel from CAD','', '| Joint | Minimum(rad) | Maximum(rad) | Minimum(deg) | Maximum(deg) |','|---|---:|---:|---:|---:|']
        for name,joint in profile['passive_joints'].items():
            rows.append(f"| {name} | {joint['min_rad']:.8f} | {joint['max_rad']:.8f} | {math.degrees(joint['min_rad']):.3f} | {math.degrees(joint['max_rad']):.3f} |")
        rows+=['','CAD BRep intersection against the adjacent bracket determines these ideal geometric travel bounds. They are not measured manufacturing tolerances, and do not imply powered control of the foot angle. Initial feet face sole-down; subsequent motion remains passive.']
        text(current/'FOOT_ANGLE_LIMITS.md','\n'.join(rows)+'\n')
    if metrics['model_id']!=profile['model_id'] or gait['model_id']!=profile['model_id']:raise ValueError('Model generation mismatch')
    if metrics['profile_sha256']!=sha(current/'model/profile.json'):raise ValueError('Trial/profile hash mismatch')
    friction=effective_friction(current/'model/robot.xml',profile,metrics)
    text(current/'effective_pad_friction.json',json.dumps(dict(values=friction,rule='Per-trial override takes priority; otherwise explicit foot geom friction from the packaged model XML'),indent=2)+'\n')
    for asset,digest in metrics['asset_sha256'].items():
        if sha(current/'model'/Path(asset.replace('\\','/')))!=digest:raise ValueError('Trial/mesh hash mismatch')
    study=ROOT/args.study
    if args.movie and not (current/'selected_movie/frame_sequence.png').exists() and (study/'frame_sequence.png').exists():
        copy(Path(args.study)/'frame_sequence.png','selected_movie/frame_sequence.png')
    manifest_name='study_manifest.json' if (study/'study_manifest.json').exists() else 'manifest.json'
    if (study/manifest_name).exists():
        study_manifest=json.loads((study/manifest_name).read_text())
        if study_manifest['model_sha256']!=sha(current/'model/robot.xml'):raise ValueError('Study/model source hash mismatch')
        copy(Path(args.study)/manifest_name,'optimization/manifest.json')
        for file,key in [('runner_at_study.py','runner_sha256'),('generator_at_study.py','generator_sha256')]:
            if (study/file).exists():
                if sha(study/file)!=study_manifest[key]:raise ValueError('Archived study source hash mismatch: '+file)
                copy(Path(args.study)/file,'optimization/source/'+file)
    for name in ('learning_curves.png','qualified_learning_histories.json','local_refinement_curve.png','cap_comparison.png','FINAL_REPORT.md','summary.json','search_summary.json','screening.json'):
        if (study/name).exists():copy(Path(args.study)/name,'optimization/'+name)
    if (study/'target_slew_comparison.png').exists():copy(Path(args.study)/'target_slew_comparison.png','optimization/cap_comparison.png')
    for name in ('pattern_posture_comparison.png','foot_contact_cycle.png','passive_foot_angles.png','foot_plots_source.json'):
        if (study/name).exists():copy(Path(args.study)/name,'images/'+name)
    detail=study/'foot_detail_provenance.json'
    if detail.exists():
        proof=json.loads(detail.read_text())
        if proof['model_id']!=profile['model_id'] or proof['target_slew_rad_s']!=metrics['paddle_slew_rad_s']:
            raise ValueError('Foot detail images are from another model or target-rate cap')
        for name in ('foot_detail_provenance.json','side_foot_detail.png','rear_foot_detail.png'):
            copy(Path(args.study)/name,'images/'+name)
    if (study/'refinement/summary.json').exists():
        copy(Path(args.study)/'refinement/summary.json','optimization/local_refinement_summary.json')
        if (study/'refinement/refinement_manifest.json').exists():
            copy(Path(args.study)/'refinement/refinement_manifest.json','optimization/local_refinement_manifest.json')
    for name in ('passive_foot_motion.png','passive_foot_motion.json'):
        if (study/name).exists():copy(Path(args.study)/name,'images/'+name)
    for source in sorted((study/'optimization').glob('*_summary.json')):
        copy(source.relative_to(ROOT),'optimization/'+source.name)
    for name in ('final_selection.json','existing_pads_60s/metrics.json'):
        if (study/name).exists():copy(Path(args.study)/name,'verification/'+name)
    failure=study/'existing_pads_failure_video'
    if (failure/'metrics.json').exists():copy(failure.relative_to(ROOT),'extras/existing_low_drag_rear')
    extras=ROOT/args.extras
    if extras.exists():
        for p in sorted(extras.iterdir()):
            if p.is_file() and p.suffix in ('.json','.png','.csv','.md'):copy(p.relative_to(ROOT),'extras/'+p.name)
            elif p.is_dir() and (p/'metrics.json').exists():copy(p.relative_to(ROOT),'extras/'+p.name)
    if args.phase_study and (ROOT/args.phase_study/'summary.json').exists():
        copy(Path(args.phase_study)/'summary.json','extras/phase_coordination/summary.json')
        for p in sorted((ROOT/args.phase_study).glob('trial_*.json')):
            copy(p.relative_to(ROOT),'extras/phase_coordination/'+p.name)
    if args.sensitivity:
        sensitivity=ROOT/args.sensitivity
        if not (sensitivity/'summary.json').exists():raise ValueError('Sensitivity study is incomplete')
        for p in sorted(sensitivity.iterdir()):
            if p.is_file() and p.suffix in ('.json','.csv','.png','.md') and p.name!='metrics.json':
                copy(p.relative_to(ROOT),'extras/sensitivity/'+p.name)
    if args.slew_study and (ROOT/args.slew_study/'summary.json').exists():
        for folder in (ROOT/args.slew_study,ROOT/args.slew_study/'upper_cap'):
            if folder.exists():
                for p in sorted(folder.iterdir()):
                    if p.is_file() and p.suffix in ('.json','.csv','.png','.md') and not p.name.startswith('local_'):
                        copy(p.relative_to(ROOT),Path('optimization/target_rate_study')/p.relative_to(ROOT/args.slew_study))
    passive_figures(current,gait,profile)
    foot_evidence_figures(current,chosen,metrics)
    speed=f"""CORRECTED PASSIVE-FOOT MODEL {profile['model_id']}
Four legs actively cycle (8 commanded joints); arms hold fixed targets; four foot-pin hinges remain passive.
Trial={metrics['duration_s']}s; settling={metrics['settle_s']}s; measured interval={metrics['measured_interval_s']:.12f}s.
Whole-body centroid forward displacement={metrics['forward_displacement_m']:.12f}m.
v=dx/dt={metrics['speed_m_s']:.12f}m/s={metrics['speed_m_s']*100:.9f}cm/s.
Complete-cycle base speed={metrics['phase_aligned_base_speed_m_s']:.12f}m/s (different estimator).
Effective friction: {json.dumps(friction)}; coefficients are assumed, not measured.
6V torque-speed envelope; target rate limiter: {slew_label(metrics)}. Estimated model mass; no hardware performance claim.
The selected movie, if included, is a separate trial with its own measured interval and metrics.
"""
    text(current/'SPEED_CALCULATION.txt',speed)
    baseline=json.loads((current/'baseline_60s/metrics.json').read_text())
    text(current/'MODEL_VERSION_NOTE.md',f'''# Model generations and valid comparisons

Rigid-foot v1 results are superseded. Unrestricted passive-foot v2 results are also superseded because rear feet became inverted. Their archived traces must not be presented as performance of the corrected robot.

This package uses **{profile['model_id']}**. Compare only actual measurements from this model generation:

| Trial | Centroid speed(cm/s) | Software target-rate cap | Duration(s) |
|---|---:|---|---:|
| Hand-coded baseline | {baseline['speed_cm_s']:.6f} | {slew_label(baseline)} | {baseline['duration_s']} |
| Selected nominal gait | {metrics['speed_cm_s']:.6f} | {slew_label(metrics)} | {metrics['duration_s']} |

The baseline-to-final difference includes gait changes and any listed target-cap change; it is not an isolated optimizer-only comparison. Motor supply and torque-speed constraints remain6V. Separate paired cap trials document software rate effects. Assumption-sensitivity cases use different friction/damping/mass values and must not replace the nominal winner's speed.
''')
    text(current/'CONTACT_REQUIREMENT.txt','Effective selected-trial friction: '+json.dumps(friction)+'. Per-trial overrides take priority; otherwise values come from the packaged model foot geoms. Empty overrides mean model defaults, not unknown friction. These coefficients are unmeasured assumptions. Do not extrapolate this result to other pads or model generations. No hardware validation is claimed.\n')
    with (current/'speed_summary.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.writer(f);writer.writerow(['quantity','value','unit'])
        for key,unit in [('duration_s','s'),('settle_s','s'),('measured_interval_s','s'),('forward_displacement_m','m'),('speed_m_s','m/s'),('speed_cm_s','cm/s'),('phase_aligned_base_speed_m_s','m/s')]:writer.writerow([key,metrics[key],unit])
    passive_guide(number,current,metrics,args)
    for metrics_file in current.rglob('metrics.json'):
        trial=json.loads(metrics_file.read_text(encoding='utf-8'))
        if trial.get('model_id')!=profile['model_id']:raise ValueError('Mixed model generation in packaged trial')
        if trial.get('profile_sha256')!=metrics['profile_sha256'] or trial.get('asset_sha256')!=metrics['asset_sha256']:
            raise ValueError('Packaged supplementary trial uses a different profile or mesh set')
        caption=(f"MuJoCo {trial['model_id']}: four freely pinned feet, ten actuators; four-leg gait, fixed arm targets. "
            f"Trial {trial['duration_s']} s, settling {trial['settle_s']} s, measured interval {trial['measured_interval_s']:.3f} s. "
            f"Whole-body centroid speed {trial['speed_m_s']:.7f} m/s ({trial['speed_m_s']*100:.5f} cm/s); "
            f"forward displacement {trial['forward_displacement_m']:.4f} m, lateral displacement {trial['lateral_displacement_m']:.4f} m. "
            f"Maximum heading error {trial.get('maximum_heading_error_deg')} deg; fallen={trial['fallen']}. "
            f"Environment={trial.get('environment','flat')}; disabled motor={trial.get('disabled_motor')}. "
            f"Effective assumed pad friction={json.dumps(effective_friction(current/'model/robot.xml',profile,trial))}. "
            f"Motor plots: radians, rad/s, N m versus seconds. 6 V envelope, target rate limiter: {slew_label(trial)}. Simulation only; not measured hardware performance.\n")
        text(metrics_file.parent/'CAPTION.txt',caption)
    text(current/'bundle_selection.json',json.dumps(vars(args),indent=2)+'\n')
    status='orientation_verified_simulation_only' if args.orientation_verified else 'rear_foot_orientation_under_review'
    if not args.orientation_verified:
        for name in ('START_HERE.md','SLIDE_BY_SLIDE.md','SPEED_CALCULATION.txt'):
            p=current/name;text(p,ORIENTATION_REVIEW+'\n\n'+p.read_text(encoding='utf-8'))
        for p in current.rglob('CAPTION.txt'):text(p,ORIENTATION_REVIEW+'\n\n'+p.read_text(encoding='utf-8'))
        text(current/'ORIENTATION_REVIEW.md','# Rear-foot orientation review\n\n'+ORIENTATION_REVIEW+'\n')
    known={r['path'] for r in records}
    for p in sorted(current.rglob('*')):
        if p.is_file() and p.relative_to(current).as_posix() not in known and p.name!='source_manifest.json':records.append(dict(path=p.relative_to(current).as_posix(),source='Generated from copied CAD/gait/telemetry by scripts/build_milestone_folders.py',sha256=sha(p),bytes=p.stat().st_size))
    text(current/'source_manifest.json',json.dumps(dict(status=status,model_id=profile['model_id'],model_source_sha256=sha(current/'model/robot.xml'),trial_compiled_model_sha256=metrics['model_sha256'],note='Runner compiled-model hash differs from source XML hash because paths,environment and friction are configured per trial; profile and every mesh hash verified.',files=records),indent=2)+'\n')
    if destination.exists():
        prior=json.loads((destination/'source_manifest.json').read_text())
        archive=out/('historical_inverted_feet' if prior['model_id']=='me193-cad-passive-v2' and profile['model_id']!=prior['model_id'] else 'historical_packages')
        if archive.exists():archive=archive/sha(destination/'source_manifest.json')[:16]
        if archive.exists():raise ValueError('Exact prior bundle already archived; preserve it and resolve replacement explicitly')
        archive.parent.mkdir(parents=True,exist_ok=True);shutil.move(str(destination),str(archive))
        text(archive.parent/'ARCHIVE_STATUS.md','Archived package bytes and manifests are preserved unchanged. Historical rigid-foot and inverted-foot v2 performance claims are superseded; do not combine them with the current model.\n')
    shutil.move(str(current),str(destination));current=destination
    text(out/'START_HERE.md',f'# Milestone {number}: corrected passive-foot evidence\n\nUse [corrected_passive_feet/START_HERE.md](corrected_passive_feet/START_HERE.md) and its slide guide. Model **{profile["model_id"]}**. Historical rigid-foot and inverted-foot results are superseded; keep their model/data pairs separate.\n')
    text(out/'SLIDE_BY_SLIDE.md','# Current slide guide\n\n[Open the corrected passive-foot slide guide](corrected_passive_feet/SLIDE_BY_SLIDE.md).\n\nHistorical rigid-foot speeds and gaits remain withdrawn.\n')
    if not args.orientation_verified:
        for name in ('START_HERE.md','SLIDE_BY_SLIDE.md'):
            p=out/name;text(p,ORIENTATION_REVIEW+'\n\n'+p.read_text(encoding='utf-8'))
    text(out/'source_manifest.json',json.dumps(dict(status=status,current_manifest='corrected_passive_feet/source_manifest.json',historical_status='superseded_models_preserved',files=[dict(path=p.relative_to(out).as_posix(),sha256=sha(p)) for p in sorted(out.rglob('*')) if p.is_file() and p!=out/'source_manifest.json']),indent=2)+'\n')
    print('Built corrected package',number,flush=True)

def foot_evidence_figures(out,trial_dir,metrics):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    legs=('fl','fr','rl','rr')
    source=trial_dir/'foot_telemetry.csv'
    if source.exists():
        data=np.genfromtxt(source,delimiter=',',names=True)
        fig,ax=plt.subplots(figsize=(11,4))
        for leg in legs:ax.plot(data['time_s'],data[leg+'_sole_tilt_deg'],label=leg.upper())
        ax.axvspan(0,metrics['settle_s'],color='gray',alpha=.15,label='Settling interval')
        ax.set(xlabel='Simulation time (s)',ylabel='Sole tilt from downward (degrees)',title='Observed foot orientation: 0 degrees sole-down; 180 degrees inverted')
        ax.legend(ncol=5);ax.grid(alpha=.2);fig.tight_layout();fig.savefig(out/'images/sole_angles.png',dpi=180);plt.close(fig)
    source=trial_dir/'foot_contact.csv'
    if source.exists():
        data=np.genfromtxt(source,delimiter=',',names=True);time=data['time_s']
        forces=np.array([data[leg+'_normal_force_N'] for leg in legs])
        thresholds=np.array([metrics.get('foot_contact',{}).get(leg,{}).get('loaded_threshold_N',.1) for leg in legs])
        loaded=forces>=thresholds[:,None]
        fig,axes=plt.subplots(2,1,figsize=(11,6),sharex=True,gridspec_kw={'height_ratios':[2,1]})
        for leg,force in zip(legs,forces):axes[0].plot(time,force,label=leg.upper(),linewidth=.8)
        axes[0].set(ylabel='Ground normal force (N)',title='Measured foot loading: contact force, not commanded gait phase');axes[0].legend(ncol=4);axes[0].grid(alpha=.2)
        axes[1].imshow(loaded,aspect='auto',interpolation='nearest',extent=[time[0],time[-1],3.5,-.5],cmap='Greens',vmin=0,vmax=1)
        axes[1].set_yticks(range(4),[leg.upper() for leg in legs]);axes[1].set(xlabel='Simulation time (s)',ylabel='Loaded feet')
        axes[1].set_title('Green = normal force at or above per-foot threshold; white = unloaded',fontsize=10)
        fig.tight_layout();fig.savefig(out/'images/foot_stance_unloading.png',dpi=180);plt.close(fig)
        fractions={}
        for leg in legs:
            stats=metrics.get('foot_contact',{}).get(leg,{})
            count=stats.get('motion_steps',0)
            fractions[leg]=100*stats.get('unloaded_motion_steps',0)/count if count else None
        text(out/'FOOT_CONTACT_EXPLANATION.txt','Loaded thresholds(N): '+json.dumps(dict(zip(legs,map(float,thresholds))))+'.\nUnloaded percentage from all motion-step counters: '+json.dumps(fractions)+'.\nThe figure classifies recorded contact-force samples, not prescribed phase or geometric foot clearance. An unloaded sample does not prove collision-free swing. Very small unloaded fractions indicate predominantly loaded/sliding propulsion, not verified lift-clear walking. Raw foot_contact.csv and foot_telemetry.csv accompany the selected trial.\n')


def passive_figures(out,gait,profile):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from me193.cad.kinematics import fk,ik
    fig,axes=plt.subplots(2,2,figsize=(10,7));rows=[]
    for leg,ax in zip(('fl','fr','rl','rr'),axes.flat):
        points=[]
        for frame in gait['trajectory']['frames']:
            q=frame['positions'];reference=(q[leg+'_hip'],q[leg+'_knee']);point=fk(profile,leg,*reference);solved=ik(profile,leg,point,reference=reference)
            error=float(np.linalg.norm(fk(profile,leg,*solved)-point));points.append(point);rows.append([leg,frame['phase'],*reference,*point,error])
        points=np.array(points);ax.plot(points[:,0]*100,points[:,2]*100);ax.set(title=leg.upper()+' controlled pin path',xlabel='Body x(cm)',ylabel='Body z(cm)');ax.axis('equal');ax.grid(alpha=.3)
    fig.suptitle('CAD FK/IK: controlled foot-pin centers, NOT rotating foot centroids');fig.tight_layout();fig.savefig(out/'images/fk_ik_pin_paths.png',dpi=180);plt.close(fig)
    with (out/'fk_ik_validation.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.writer(f);writer.writerow(['leg','phase','hip_rad','knee_rad','pin_x_m','pin_y_m','pin_z_m','ik_roundtrip_error_m']);writer.writerows(rows)
    text(out/'FK_IK.txt','p_pin = hip_origin + Ry(qhip) @ (knee_vector + Ry(qknee) @ pin_vector).\nIK chooses the reachable branch nearest the reference and enforces motor-joint limits. Passive pin angle is not actuated by IK. Constant pin height does not imply constant sole height or confirmed unloading.\nMaximum FK/IK roundtrip residual='+str(max(r[-1] for r in rows))+'m.\n')
    urdf=ET.parse(out/'model/robot.urdf').getroot();links=[(e.get('name'),float(e.find('inertial/mass').get('value'))) for e in urdf.findall('link')]
    fig,ax=plt.subplots(figsize=(10,6));ax.barh([n for n,m in links],[m for n,m in links]);ax.set(xlabel='Estimated mass(kg)',title=f'Corrected link allocation: {sum(m for n,m in links):.6f}kg, no foot double-counting');fig.tight_layout();fig.savefig(out/'images/link_mass_breakdown.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(15,5))
    for ax,path,title in zip(axes[:2],(out/'images/cad_appearance.png',out/'urdf_slides/complete_robot.png'),('CAD appearance','Corrected MuJoCo model')):
        ax.imshow(plt.imread(path));ax.set_title(title);ax.axis('off')
    axes[2].text(.5,.5,'Physical robot photo\nAdd your own if available',ha='center',va='center',fontsize=18);axes[2].set_title('Physical robot');axes[2].axis('off')
    fig.suptitle('ME193: freely pinned feet, ten actuators and four passive hinges');fig.tight_layout();fig.savefig(out/'images/cad_simulation_comparison.png',dpi=160);plt.close(fig)
    phase_file=out/'extras/phase_coordination/summary.json'
    if phase_file.exists():
        report=json.loads(phase_file.read_text());trials=report['trials'];verified=report['verified']
        fig,axes=plt.subplots(1,2,figsize=(11,4))
        axes[0].bar([str(r['source']['parameters']['rear_phase_shift_cycles']) for r in trials],[100*r['metrics']['phase_aligned_base_speed_m_s'] for r in trials],color=['#218579' if r['qualified'] else '#ad6666' for r in trials])
        axes[0].set(title='Separate phase screening',xlabel='Rear phase shift (cycles)',ylabel='Cycle-aligned base speed (cm/s)')
        axes[1].bar([str(r['source']['parameters']['rear_phase_shift_cycles']) for r in verified],[100*r['metrics']['60']['phase_aligned_base_speed_m_s'] for r in verified],color=['#218579' if r['qualified'] else '#ad6666' for r in verified])
        axes[1].set(title='Long verification (60 s)',xlabel='Rear phase shift (cycles)',ylabel='Cycle-aligned base speed (cm/s)')
        fig.suptitle('Alternative coordination study; separate from main optimization');fig.tight_layout();fig.savefig(phase_file.parent/'comparison.png',dpi=170);plt.close(fig)

def passive_guide(number,out,m,args):
    movie='selected_movie' if args.movie else None;selected='selected_60s' if args.verification else 'baseline_60s'
    headline=f"{m['speed_m_s']:.7f}m/s = {100*m['speed_m_s']:.5f}cm/s"
    physics_assets=['MODEL_ASSUMPTIONS.md','images/link_mass_breakdown.png']
    for name in ('FOOT_ANGLE_LIMITS.md','images/cad_angular_limits.png','images/passive_foot_motion.png'):
        if (out/name).exists():physics_assets.append(name)
    text(out/'START_HERE.md',f'# Milestone {number}: corrected model\n\nModel **{m["model_id"]}**, four-leg propulsion, eight cycling leg actuators, two fixed arm targets, four unactuated passive foot-pin joints. No rigid-foot performance claims are reused.\n\nStart with [SLIDE_BY_SLIDE.md](SLIDE_BY_SLIDE.md). The '+('selected finalist' if args.verification else 'verified hand-coded baseline')+f' has measured whole-body centroid speed **{headline}** over a {m["duration_s"]}s trial excluding {m["settle_s"]}s settling. [Calculation](SPEED_CALCULATION.txt). '+('Movie and frame sequence are in [selected_movie](selected_movie).' if movie else 'Final selected movie and optimized candidate are still pending; do not present this baseline as the final optimized winner.')+'\n\nFill your own title details: Printable Robotics ME193, Fall Semester, Assignment '+str(number)+', Full name(s), Student ID(s), actual Date/Time Submitted, Grace hours(before/used or gained/after), robot title. Physical photos and publication URLs/screenshots are yours to add.\n\nKeep the model folder intact; all mesh paths resolve locally. Passive pin joints have no actuator torque. Read the model-specific CAD travel limits and assumed damping in the model assumptions; pin friction and manufactured tolerances remain unmeasured. [Model assumptions](MODEL_ASSUMPTIONS.md).\n\nSuggested layout:16:9, titles28–32pt, body18–22pt, one font family, aligned images. Full XML snippets may need continuation slides; never omit the base-link code to fit.\n')
    slides=[('Required title','images/cad_appearance.png','Add personal/submission/grace fields; no fabricated data.'),('CAD and corrected simulation','images/cad_simulation_comparison.png','CAD appearance beside MuJoCo model; add physical photo if available.'),('Passive-foot physics','; '.join(physics_assets),'15links,14hinges,10actuators. Four unactuated foot pins; CAD travel limits and observed motion ranges are distinct quantities. Mass/inertia reassigned without double counting.'),('Hand-coded gait baseline','baseline_60s/centroid.png; baseline_60s/motor_telemetry.png','Four-leg Cartesian crawl; all8leg motors cycle; arms fixed. Read baseline metrics, not finalist speed.'),('Movement video and sequence',(movie+'/gait.mp4; '+movie+'/frame_sequence.png') if movie else 'baseline_30s/centroid.png','30s corrected-model movie when supplied; otherwise movie pending.'),('Centroid and speed',selected+'/centroid.png; SPEED_CALCULATION.txt',headline+'; full-body COM, separate from cycle-aligned base speed.'),('Motor traces',selected+'/motor_telemetry.png',f'Angles rad, velocities rad/s, torques Nm;6V torque-speed envelope,target rate limiter: {slew_label(m)}.'),('Forward/inverse kinematics','images/fk_ik_pin_paths.png; FK_IK.txt','FK/IK targets foot-pin centers. Freely rotating feet change sole/centroid orientation; do not call these foot-centroid trajectories.'),('Random/hill-climber/CEM learning curves','optimization/learning_curves.png' if (out/'optimization/learning_curves.png').exists() else 'optimization/manifest.json','Main study:72 evaluations,8 per method/seed and3 seeds each. Mean plus/minus SD across seeds. A zero means no qualifying candidate yet, not a measured stationary robot. See copied qualified histories and manifest; long qualification remains separate.'),('Model limitations and verification',selected+'/metrics.json','Show measured heading,lateral drift,actual joint margins and falls. Contact coefficients and pin damping remain assumptions.')]
    extras_pages={}
    slides.append(('Model generations and baseline comparison','MODEL_VERSION_NOTE.md','Old rigid-foot and inverted-foot results are superseded. The corrected-model baseline and final nominal result have their own measured speeds and target-rate settings.'))
    if (out/'images/pattern_posture_comparison.png').exists():
        extras_pages['patterns']=str(len(slides)+1);slides.append(('Other coordination patterns and postures','images/pattern_posture_comparison.png; optimization/search_summary.json','Actual corrected-model experiments. Report failed or slower patterns honestly; do not infer lift-clear walking from planned pin trajectories.'))
    if (out/'images/rear_foot_detail.png').exists():
        slides.append(('Foot orientation close-ups','images/side_foot_detail.png; images/rear_foot_detail.png; images/foot_detail_provenance.json','Actual corrected simulation views. Red arrows show measured outward sole normals; arrows are visual overlays, not forces or cosmetic foot rotations.'))
    if (out/'optimization/cap_comparison.png').exists():
        slides.append(('Software target-rate comparison','optimization/cap_comparison.png; optimization/target_rate_study/summary.json','Compare measured target-rate settings with the same6V motor torque-speed envelope. Later cap/refinement trials are separate from the main72-evaluation method comparison.'))
    if (out/'extras/phase_coordination/comparison.png').exists():
        extras_pages['phase']=str(len(slides)+1);slides.append(('Alternative phase coordination','extras/phase_coordination/comparison.png; extras/phase_coordination/summary.json','Six measured rear-phase variants and two long verifications form a separate experiment. Read their own target-rate limits and durations; do not combine scores with the main optimization.'))
    if (out/'extras/sensitivity/summary.json').exists():
        files=['extras/sensitivity/'+p.name for p in sorted((out/'extras/sensitivity').glob('*.png'))]
        files+=['extras/sensitivity/summary.json']
        slides.append(('Fixed-gait assumption sensitivity','; '.join(files),'One selected gait tested under separately varied contact friction, passive damping and printed-mass assumptions. Variant mass changes recompute component COM/inertia. These are sensitivity scenarios, not measured uncertainty distributions or reoptimized winners; the fastest scenario is NOT the nominal optimizer result.'))
    if (out/'images/sole_angles.png').exists():
        slides.append(('Observed foot orientation','images/sole_angles.png; '+selected+'/foot_telemetry.csv','All four observed sole angles through the actual trial. Zero means sole-down;180degrees means inverted. These are measurements from simulation, not cosmetic mesh rotations.'))
    if (out/'images/foot_stance_unloading.png').exists():
        slides.append(('Measured stance and unloading','images/foot_stance_unloading.png; FOOT_CONTACT_EXPLANATION.txt; '+selected+'/foot_contact.csv','Normal-force thresholds classify loaded/unloaded samples. Do not call commanded recovery a successful swing unless contact evidence supports it.'))
    if (out/'extras/existing_low_drag_rear/metrics.json').exists():
        slides.append(('Contact requirement: existing rear pads fail direction','extras/existing_low_drag_rear/centroid.png; extras/existing_low_drag_rear/gait.mp4','Same gait with front μ=.8,rear μ=.1. This is a failed heading comparison, not a recommended straight gait. The selected result assumes μ=.8 on ALL feet.'))
    if (out/'optimization/local_refinement_curve.png').exists():
        slides.append(('Final gait selection: separate local refinement','optimization/local_refinement_curve.png; optimization/FINAL_REPORT.md','The final gait was selected after additional local refinement and30/60s verification. Do not attribute this final speed directly to the equal-budget random/hill-climber/CEM comparison. All4 feet require assumedμ=.8.'))
    extra_slides=[('sinusoidal','Hand-coded sinusoidal comparison','extras/sinusoidal/motor_telemetry.png; extras/sinusoidal/centroid.png','Four legs use joint-space sinusoids; distinct from IK crawl. Read the measured speed and fallen status in this trial’s CAPTION.txt. This comparison has measured plots, not a separate movie.'),('environments','Wind and obstacle experiments','extras/wind/centroid.png; extras/obstacle/centroid.png','Same selected gait and corrected model. Read each trial’s measured speed, heading and falls in CAPTION.txt. An obstacle placed in the scene is not proof of encounter or traversal.'),('damage','Disabled front-left knee','extras/disabled_fl_knee/motor_telemetry.png; extras/disabled_fl_knee/centroid.png','Disabled front-left knee: report this trial’s measured speed, heading and falls. Testing damage does not establish robustness.'),('multiobjective','Matched multi-objective comparison','extras/multiobjective_comparison.png; extras/multiobjective_comparison.json','Matched search budgets compare a speed objective with energy/impact penalties; see the copied result JSON for exact seed, budget and duration. Compare measured outcomes; no energy/impact improvement is assumed. Mechanical work is not electrical consumption; single-seed comparison is not statistical superiority.')]
    for key,title,files,caption in extra_slides:
        if all((out/name.strip()).exists() for name in files.split(';')):
            def observed(case):
                value=json.loads((out/'extras'/case/'metrics.json').read_text())
                return f"{case}: COM{value['speed_cm_s']:.4f}cm/s, {'fell' if value['fallen'] else 'stayed upright'}, final yaw{value['final_heading_change_deg']:.2f}degrees. "
            if key=='sinusoidal':caption=observed('sinusoidal')+'Four-leg joint-space sinusoid, distinct from IK crawl; its pure sinusoid has no trajectory target-rate limiter.'
            elif key=='environments':caption=observed('wind')+observed('obstacle')+'A placed obstacle does not establish encounter or successful traversal; inspect the actual trace.'
            elif key=='damage':caption=observed('disabled_fl_knee')+'Remaining upright does not establish robust forward locomotion; apply the same directional gates.'
            extras_pages[key]=str(len(slides)+1);slides.append((title,files,caption))
    appendix_start=len(slides)+1
    if number==9:
        for e in ET.parse(out/'model/robot.urdf').getroot():
            if e.tag in ('link','joint'):
                base=f"urdf_slides/{e.tag}_{e.get('name')}";slides.append((f"Full URDF {e.tag}: {e.get('name')}",base+'.png; '+base+'.xml','Paste complete XML and highlight; passive pin joints are unactuated; inspect the model-specific limit entries. Split lengthy code into continuation slides.'))
    content='# Slide-by-slide assembly guide\n\n'+ '\n\n'.join(f'## Page {i}: {title}\n\nAssets: '+ '; '.join(f'[{a.strip()}]({a.strip()})' for a in files.split(';'))+'\n\nCaption: '+caption for i,(title,files,caption) in enumerate(slides,1))
    if number==9:
        appendix=f'{appendix_start}–{len(slides)}'
        pages=['1','All','Pending','2–3','5','6','7','3,'+appendix,'3,'+appendix,appendix,extras_pages.get('sinusoidal','Not yet supplied'),'8','8',','.join(['4']+[extras_pages[k] for k in ('patterns','phase','sinusoidal') if k in extras_pages]),'Not attempted',extras_pages.get('environments','Not yet supplied'),'Pending']
        states=['Personal fields required','Formatting required','Not posted','Ready','Ready' if movie else 'Movie pending','Ready','Ready','Ready estimated','Ready proxy contacts','Ready motor and model-specific passive travel limits','Ready' if 'sinusoidal' in extras_pages else 'No claim','Ready','Ready','Ready; corrected screening','No claim','Ready; tested, not guaranteed successful' if 'environments' in extras_pages else 'No claim','Not posted'];rubric=R9
    else:
        pages=['1','All','5–6','9 left panel','9 middle panel','9 right panel','9','7',extras_pages.get('multiobjective','Not yet supplied'),'Not attempted',extras_pages.get('environments','Not yet supplied'),extras_pages.get('damage','Not yet supplied'),'Pending']
        ready='Ready' if (out/'optimization/learning_curves.png').exists() else 'Plot pending'
        states=['Personal fields required','Formatting required','Ready' if movie else 'Movie pending',ready,ready,ready,ready,'Ready','Ready' if 'multiobjective' in extras_pages else 'No corrected-model evidence','No claim','Ready' if 'environments' in extras_pages else 'No corrected-model evidence','Ready' if 'damage' in extras_pages else 'No corrected-model evidence','Not posted'];rubric=R10
    content+='\n\n## Final page: exact rubric checklist\n\nAvailable points are reproduced below. Proposed claims apply only after the linked slides are assembled. Maximum assignment grade100; final grading belongs to the instructor. Adjust page numbers after adding XML continuation slides.\n\n| Points | Exact wording | Suggested page | Status | Proposed points |\n|---:|---|---|---|---:|\n'
    content+='\n'.join(f'| {points} | {label} | {page} | {state} | {points if state.startswith("Ready") else 0} |' for (points,label),page,state in zip(rubric,pages,states))
    content+='\n\nOnly newly run corrected-model extras can support the listed claims; historical rigid-foot data are excluded. Add real discussion-board/portfolio screenshots and URLs only after posting. [Contact requirement](CONTACT_REQUIREMENT.txt): selected straight speed assumes ALL FOUR feet have sliding friction0.8. Different pad conditions require their own measured qualification; do not reuse results across model versions.\n'
    text(out/'SLIDE_BY_SLIDE.md',content)

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description='Build corrected passive-foot slide evidence without creating PowerPoint')
    parser.add_argument('--verification',help='Selected corrected60s trial folder; default packages verified baseline only')
    parser.add_argument('--movie',help='Selected corrected30s video trial folder')
    parser.add_argument('--study')
    parser.add_argument('--model')
    parser.add_argument('--inspection')
    parser.add_argument('--assumptions')
    parser.add_argument('--extras')
    parser.add_argument('--sensitivity',help='Fixed-gait sensitivity report folder; only summary/plots/tables are copied, never variant meshes')
    parser.add_argument('--phase-study',help='Separate measured phase-coordination study')
    parser.add_argument('--slew-study',help='Measured software target-rate-cap comparison; motor voltage unchanged')
    parser.add_argument('--orientation-verified',action='store_true',help='Only after corrected-orientation long trials are independently qualified')
    arguments=parser.parse_args()
    saved=ROOT/'Milestone 9/corrected_passive_feet/bundle_selection.json'
    if not any((arguments.verification,arguments.movie,arguments.model,arguments.study)) and saved.exists():
        previous=json.loads(saved.read_text(encoding='utf-8'))
        for key,value in previous.items():
            if hasattr(arguments,key):setattr(arguments,key,value)
    arguments.model=arguments.model or 'models/cad_passive'
    bracket=Path(arguments.model).name=='cad_bracket'
    arguments.study=arguments.study or ('artifacts/cad_quadruped_bracket' if bracket else 'artifacts/cad_quadruped_passive')
    arguments.inspection=arguments.inspection or ('artifacts/cad_bracket_inspection' if bracket else 'artifacts/cad_passive_inspection')
    arguments.assumptions=arguments.assumptions or ('docs/bracket-feet-model.md' if bracket else 'docs/passive-feet-model.md')
    arguments.extras=arguments.extras or ('artifacts/cad_bracket_extras' if bracket else 'artifacts/cad_passive_extras')
    if bracket:
        arguments.phase_study=arguments.phase_study or 'artifacts/cad_bracket_phase_search'
        arguments.slew_study=arguments.slew_study or 'artifacts/cad_bracket_slew_search'
    for number in (9,10):build_passive(arguments,number)

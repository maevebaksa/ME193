"""Curate portable, traceable Milestone 9/10 slide ingredients; never invent evidence."""

import csv

import hashlib

import json

import shutil

from pathlib import Path

import sys

import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]

sys.path.insert(0,str(ROOT))

R9=[(5,'Title page correct and complete'),(5,'Slides nicely formatted (e.g. consistent fonts/sizes, aligned images/text)'),(10,'posting some video of the simulated robot on discussion board (show screenshot, provide link)'),(10,'Screenshots of simulated robot'),(10,'robot moving (frames + link to video)'),(10,'Position of robot centroid determined and speed calculated'),(10,'Plotted motor angles/speed/torque as function of time.'),(10,'Mass/inertia properties included in URDF'),(10,'Contact/collision included in URDF'),(10,'Joint limits included in URDF'),(10,'Sinusoidal gait used'),(10,'Forward kinematics calculated'),(10,'Inverse kinematics used in motion planning'),(10,'Other locomotion patterns tried'),(10,'Other goals tried (e.g. jumping)'),(10,'Other environments tried (e.g. obstacles, wind)'),(10,'Post video of your simulated robot on your online portfolio (include screenshot and link)')]

R10=[(5,'Title page correct and complete'),(5,'Slides nicely formatted (e.g. consistent fonts/sizes, aligned images/text)'),(10,'robot moving (frames + link to video)'),(10,'Learning curve (best speed as function of iteration) – Random search'),(10,'Learning curve (best speed as function of iteration) – Hill climber'),(10,'Learning curve (best speed as function of iteration) – Other (e.g. GA, RL)'),(10,'Learning curve error bars show from multiple runs'),(10,'plots of motor speed/position/torques'),(10,'Multi-objective optimizations (maximize energy efficiency, minimize impact)'),(10,'Other goals tried (e.g. jumping, turning)'),(10,'Other environments tried (e.g. obstacles, wind)'),(10,'Other damage scenarios (e.g. motor disabled)'),(10,'post video of your optimized robot gait on your online portfolio (include screenshot and link)')]

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def text(path,value):path.parent.mkdir(parents=True,exist_ok=True);path.write_text(value,encoding='utf-8')

def build_passive(args,number):
    out=ROOT/f'Milestone {number}';current=out/'corrected_passive_feet';current.mkdir(parents=True,exist_ok=True)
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
    copy('models/cad_passive','model')
    copy('artifacts/cad_passive_inspection/slide_assets','urdf_slides')
    copy('docs/passive-feet-model.md','MODEL_ASSUMPTIONS.md')
    copy('configs/component_masses.json','model/component_masses.json')
    copy('docs/component-mass-sources.md','model/component-mass-sources.md')
    copy('artifacts/cad_passive_inspection/mass_breakdown.png','images/component_mass_breakdown.png')
    copy('artifacts/cad_passive_inspection/mass_summary.json','model/mass_summary.json')
    copy('docs/cad-mass-report.md','model/cad-mass-report.md')
    copy('artifacts/cad_inspection/cad_model_render.png','images/cad_appearance.png')
    for name in ('baseline_30s','baseline_60s'):
        copy('artifacts/cad_quadruped_passive/'+name,name)
    if args.verification:copy(args.verification,'selected_60s')
    if args.movie:copy(args.movie,'selected_movie')
    chosen=current/('selected_60s' if args.verification else 'baseline_60s')
    metrics=json.loads((chosen/'metrics.json').read_text());gait=json.loads((chosen/'gait.json').read_text())
    if args.movie:
        filmed=json.loads((current/'selected_movie/gait.json').read_text())
        if any(filmed.get(key)!=gait.get(key) for key in ('model_id','frequency_hz','joints','trajectory')):
            raise ValueError('Selected movie and60s verification do not use the same commanded gait')
    profile=json.loads((current/'model/profile.json').read_text())
    if metrics['model_id']!=profile['model_id'] or gait['model_id']!=profile['model_id']:raise ValueError('Model generation mismatch')
    if metrics['profile_sha256']!=sha(current/'model/profile.json'):raise ValueError('Trial/profile hash mismatch')
    for asset,digest in metrics['asset_sha256'].items():
        if sha(current/'model'/Path(asset.replace('\\','/')))!=digest:raise ValueError('Trial/mesh hash mismatch')
    study=ROOT/args.study
    if args.movie and not (current/'selected_movie/frame_sequence.png').exists() and (study/'frame_sequence.png').exists():
        copy(Path(args.study)/'frame_sequence.png','selected_movie/frame_sequence.png')
    if (study/'manifest.json').exists():
        study_manifest=json.loads((study/'manifest.json').read_text())
        if study_manifest['model_sha256']!=sha(current/'model/robot.xml'):raise ValueError('Study/model source hash mismatch')
        copy(Path(args.study)/'manifest.json','optimization/manifest.json')
    for name in ('learning_curves.png','local_refinement_curve.png','FINAL_REPORT.md','summary.json','screening.json'):
        if (study/name).exists():copy(Path(args.study)/name,'optimization/'+name)
    for name in ('passive_foot_motion.png','passive_foot_motion.json'):
        if (study/name).exists():copy(Path(args.study)/name,'images/'+name)
    for source in sorted((study/'optimization').glob('*_summary.json')):
        copy(source.relative_to(ROOT),'optimization/'+source.name)
    for name in ('final_selection.json','existing_pads_60s/metrics.json'):
        if (study/name).exists():copy(Path(args.study)/name,'verification/'+name)
    failure=study/'existing_pads_failure_video'
    if (failure/'metrics.json').exists():copy(failure.relative_to(ROOT),'extras/existing_low_drag_rear')
    extras=ROOT/'artifacts/cad_passive_extras'
    if extras.exists():
        for p in sorted(extras.iterdir()):
            if p.is_file() and p.suffix in ('.json','.png','.csv','.md'):copy(p.relative_to(ROOT),'extras/'+p.name)
            elif p.is_dir() and (p/'metrics.json').exists():copy(p.relative_to(ROOT),'extras/'+p.name)
    passive_figures(current,gait,profile)
    speed=f"""CORRECTED PASSIVE-FOOT MODEL {profile['model_id']}
Four legs actively cycle (8 commanded joints); arms hold fixed targets; four foot-pin hinges remain passive.
Trial={metrics['duration_s']}s; settling={metrics['settle_s']}s; measured interval={metrics['measured_interval_s']:.12f}s.
Whole-body centroid forward displacement={metrics['forward_displacement_m']:.12f}m.
v=dx/dt={metrics['speed_m_s']:.12f}m/s={metrics['speed_m_s']*100:.9f}cm/s.
Complete-cycle base speed={metrics['phase_aligned_base_speed_m_s']:.12f}m/s (different estimator).
Friction: {json.dumps(metrics['pad_friction'])}; coefficients are assumed, not measured.
6V torque-speed envelope;1rad/s target slew. Estimated model mass; no hardware performance claim.
The selected movie, if included, is a separate trial with its own measured interval and metrics.
"""
    text(current/'SPEED_CALCULATION.txt',speed)
    text(current/'CONTACT_REQUIREMENT.txt','The selected all-grippy study assumes sliding friction mu=0.8 at ALL FOUR FEET, torsional0.005, rolling0.0001. These coefficients are unmeasured. The existing front0.8/rear0.1 pad scenario is a different condition and failed heading qualification; do not claim this selected straight speed for those pads. No hardware validation is claimed.\n')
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
            f"Assumed pad friction={json.dumps(trial['pad_friction'])}. "
            "Motor plots: radians, rad/s, N m versus seconds. 6 V envelope, 1 rad/s target slew. Simulation only; not measured hardware performance.\n")
        text(metrics_file.parent/'CAPTION.txt',caption)
    text(current/'bundle_selection.json',json.dumps(dict(verification=args.verification,movie=args.movie,study=args.study),indent=2)+'\n')
    known={r['path'] for r in records}
    for p in sorted(current.rglob('*')):
        if p.is_file() and p.relative_to(current).as_posix() not in known and p.name!='source_manifest.json':records.append(dict(path=p.relative_to(current).as_posix(),source='Generated from copied CAD/gait/telemetry by scripts/build_milestone_folders.py',sha256=sha(p),bytes=p.stat().st_size))
    text(current/'source_manifest.json',json.dumps(dict(model_id=profile['model_id'],model_source_sha256=sha(current/'model/robot.xml'),trial_compiled_model_sha256=metrics['model_sha256'],note='Runner compiled-model hash differs from source XML hash because paths,environment and friction are configured per trial; profile and every mesh hash verified.',files=records),indent=2)+'\n')
    text(out/'START_HERE.md',f'# Milestone {number}: corrected passive-foot evidence\n\nUse [corrected_passive_feet/START_HERE.md](corrected_passive_feet/START_HERE.md) and its slide guide. This is model me193-cad-passive-v2 with four freely hinged feet and four-leg propulsion.\n\nThe [historical_rigid_feet](historical_rigid_feet) folder is superseded physics. Do not use its performance claims or combine its plots with the corrected model.\n')
    text(out/'SLIDE_BY_SLIDE.md','# Current slide guide\n\n[Open the corrected passive-foot slide guide](corrected_passive_feet/SLIDE_BY_SLIDE.md).\n\nHistorical rigid-foot speeds and gaits remain withdrawn.\n')
    text(out/'source_manifest.json',json.dumps(dict(status='corrected_passive_model_evidence_available',current_manifest='corrected_passive_feet/source_manifest.json',historical_status='superseded_rigid_foot_physics',files=[dict(path=p.relative_to(out).as_posix(),sha256=sha(p)) for p in sorted(out.rglob('*')) if p.is_file() and p!=out/'source_manifest.json']),indent=2)+'\n')
    print('Built corrected package',number,flush=True)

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

def passive_guide(number,out,m,args):
    movie='selected_movie' if args.movie else None;selected='selected_60s' if args.verification else 'baseline_60s'
    headline=f"{m['speed_m_s']:.7f}m/s = {100*m['speed_m_s']:.5f}cm/s"
    text(out/'START_HERE.md',f'# Milestone {number}: corrected model\n\nModel **me193-cad-passive-v2**, four-leg propulsion, eight cycling leg actuators, two fixed arm targets, four freely rotating passive foot-pin joints. No rigid-foot performance claims are reused.\n\nStart with [SLIDE_BY_SLIDE.md](SLIDE_BY_SLIDE.md). The '+('selected finalist' if args.verification else 'verified hand-coded baseline')+f' has measured whole-body centroid speed **{headline}** over a {m["duration_s"]}s trial excluding {m["settle_s"]}s settling. [Calculation](SPEED_CALCULATION.txt). '+('Movie and frame sequence are in [selected_movie](selected_movie).' if movie else 'Final selected movie and optimized candidate are still pending; do not present this baseline as the final optimized winner.')+'\n\nFill your own title details: Printable Robotics ME193, Fall Semester, Assignment '+str(number)+', Full name(s), Student ID(s), actual Date/Time Submitted, Grace hours(before/used or gained/after), robot title. Physical photos and publication URLs/screenshots are yours to add.\n\nKeep the model folder intact; all mesh paths resolve locally. Passive joints are continuous with zero commanded torque, zero spring stiffness/friction loss,0.001Nm·s/rad assumed damping. Hardware interference/stops and pin friction are unmeasured. [Model assumptions](MODEL_ASSUMPTIONS.md).\n\nSuggested layout:16:9, titles28–32pt, body18–22pt, one font family, aligned images. Full XML snippets may need continuation slides; never omit the base-link code to fit.\n')
    slides=[('Required title','images/cad_appearance.png','Add personal/submission/grace fields; no fabricated data.'),('CAD and corrected simulation','images/cad_simulation_comparison.png','CAD appearance beside MuJoCo model; add physical photo if available.'),('Passive-foot physics','MODEL_ASSUMPTIONS.md; images/link_mass_breakdown.png; images/passive_foot_motion.png','15links,14hinges,10actuators. Four unactuated continuous foot pins; observed angle ranges are not mechanical limits. Mass/inertia reassigned without double counting.'),('Hand-coded gait baseline','baseline_60s/centroid.png; baseline_60s/motor_telemetry.png','Four-leg Cartesian crawl; all8leg motors cycle; arms fixed. Read baseline metrics, not finalist speed.'),('Movement video and sequence',(movie+'/gait.mp4; '+movie+'/frame_sequence.png') if movie else 'baseline_30s/centroid.png','30s corrected-model movie when supplied; otherwise movie pending.'),('Centroid and speed',selected+'/centroid.png; SPEED_CALCULATION.txt',headline+'; full-body COM, separate from cycle-aligned base speed.'),('Motor traces',selected+'/motor_telemetry.png','Angles rad, velocities rad/s, torques Nm;6V torque-speed envelope,1rad/s target slew.'),('Forward/inverse kinematics','images/fk_ik_pin_paths.png; FK_IK.txt','FK/IK targets foot-pin centers. Freely rotating feet change sole/centroid orientation; do not call these foot-centroid trajectories.'),('Random/hill-climber/CEM learning curves','optimization/learning_curves.png' if (out/'optimization/learning_curves.png').exists() else 'optimization/manifest.json','Three seeds per method; same8-evaluation budget,18s/3ssettle. Curves show best upright forward component, not automatic long straight qualification.'),('Model limitations and verification',selected+'/metrics.json','Show measured heading,lateral drift,actual joint margins and falls. Contact coefficients and pin damping remain assumptions.')]
    extras_pages={}
    if (out/'extras/existing_low_drag_rear/metrics.json').exists():
        slides.append(('Contact requirement: existing rear pads fail direction','extras/existing_low_drag_rear/centroid.png; extras/existing_low_drag_rear/gait.mp4','Same gait with front μ=.8,rear μ=.1. This is a failed heading comparison, not a recommended straight gait. The selected result assumes μ=.8 on ALL feet.'))
    if (out/'optimization/local_refinement_curve.png').exists():
        slides.append(('Final gait selection: separate local refinement','optimization/local_refinement_curve.png; optimization/FINAL_REPORT.md','The final gait was selected after additional local refinement and30/60s verification. Do not attribute this final speed directly to the equal-budget random/hill-climber/CEM comparison. All4 feet require assumedμ=.8.'))
    extra_slides=[('sinusoidal','Hand-coded sinusoidal comparison','extras/sinusoidal/motor_telemetry.png; extras/sinusoidal/centroid.png','Four legs use joint-space sinusoids; distinct from IK crawl. Measured COM speed -1.2065 cm/s: backward, upright. This comparison has measured plots, not a separate movie.'),('environments','Wind and obstacle experiments','extras/wind/centroid.png; extras/obstacle/centroid.png','Same selected gait and corrected model. Wind COM2.4511 cm/s; obstacle COM1.1205 cm/s, both upright. An obstacle placed in the scene is not proof of encounter or traversal.'),('damage','Disabled front-left knee','extras/disabled_fl_knee/motor_telemetry.png; extras/disabled_fl_knee/centroid.png','Disabled front-left knee: COM -0.0566 cm/s, fell, final yaw -25.818 degrees. This is a failed damage trial, not successful robustness.'),('multiobjective','Matched multi-objective comparison','extras/multiobjective_comparison.png; extras/multiobjective_comparison.json','Two8-evaluation hill climbs with seed4: speed objective versus energy/impact penalties.30s verification. Both searches selected the same candidate; no energy/impact improvement was found. Mechanical work is not electrical consumption; single-seed comparison is not statistical superiority.')]
    for key,title,files,caption in extra_slides:
        if all((out/name.strip()).exists() for name in files.split(';')):
            extras_pages[key]=str(len(slides)+1);slides.append((title,files,caption))
    appendix_start=len(slides)+1
    if number==9:
        for e in ET.parse(out/'model/robot.urdf').getroot():
            if e.tag in ('link','joint'):
                base=f"urdf_slides/{e.tag}_{e.get('name')}";slides.append((f"Full URDF {e.tag}: {e.get('name')}",base+'.png; '+base+'.xml','Paste complete XML and highlight; passive pin joint is continuous and unactuated. Split lengthy code into continuation slides.'))
    content='# Slide-by-slide assembly guide\n\n'+ '\n\n'.join(f'## Page {i}: {title}\n\nAssets: '+ '; '.join(f'[{a.strip()}]({a.strip()})' for a in files.split(';'))+'\n\nCaption: '+caption for i,(title,files,caption) in enumerate(slides,1))
    if number==9:
        appendix=f'{appendix_start}–{len(slides)}'
        pages=['1','All','Pending','2–3','5','6','7','3,'+appendix,'3,'+appendix,appendix,extras_pages.get('sinusoidal','Not yet supplied'),'8','8','4,9','Not attempted',extras_pages.get('environments','Not yet supplied'),'Pending']
        states=['Personal fields required','Formatting required','Not posted','Ready','Ready' if movie else 'Movie pending','Ready','Ready','Ready estimated','Ready proxy contacts','Ready motor limits; passive hinges continuous','Ready' if 'sinusoidal' in extras_pages else 'No claim','Ready','Ready','Ready; corrected screening','No claim','Ready; tested, not guaranteed successful' if 'environments' in extras_pages else 'No claim','Not posted'];rubric=R9
    else:
        pages=['1','All','5–6','9 left panel','9 middle panel','9 right panel','9','7',extras_pages.get('multiobjective','Not yet supplied'),'Not attempted',extras_pages.get('environments','Not yet supplied'),extras_pages.get('damage','Not yet supplied'),'Pending']
        ready='Ready' if (out/'optimization/learning_curves.png').exists() else 'Plot pending'
        states=['Personal fields required','Formatting required','Ready' if movie else 'Movie pending',ready,ready,ready,ready,'Ready','Ready' if 'multiobjective' in extras_pages else 'No corrected-model evidence','No claim','Ready' if 'environments' in extras_pages else 'No corrected-model evidence','Ready' if 'damage' in extras_pages else 'No corrected-model evidence','Not posted'];rubric=R10
    content+='\n\n## Final page: exact rubric checklist\n\nAvailable points are reproduced below. Proposed claims apply only after the linked slides are assembled. Maximum assignment grade100; final grading belongs to the instructor. Adjust page numbers after adding XML continuation slides.\n\n| Points | Exact wording | Suggested page | Status | Proposed points |\n|---:|---|---|---|---:|\n'
    content+='\n'.join(f'| {points} | {label} | {page} | {state} | {points if state.startswith("Ready") else 0} |' for (points,label),page,state in zip(rubric,pages,states))
    content+='\n\nOnly newly run corrected-model extras can support the listed claims; historical rigid-foot data are excluded. Add real discussion-board/portfolio screenshots and URLs only after posting. [Contact requirement](CONTACT_REQUIREMENT.txt): selected straight speed assumes ALL FOUR feet have sliding friction0.8. Existing low-drag rear pads are a different tested condition that fails heading qualification.\n'
    text(out/'SLIDE_BY_SLIDE.md',content)

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description='Build corrected passive-foot slide evidence without creating PowerPoint')
    parser.add_argument('--verification',help='Selected corrected60s trial folder; default packages verified baseline only')
    parser.add_argument('--movie',help='Selected corrected30s video trial folder')
    parser.add_argument('--study',default='artifacts/cad_quadruped_passive')
    arguments=parser.parse_args()
    saved=ROOT/'Milestone 9/corrected_passive_feet/bundle_selection.json'
    if arguments.verification is None and arguments.movie is None and saved.exists():
        previous=json.loads(saved.read_text(encoding='utf-8'))
        arguments.verification=previous.get('verification');arguments.movie=previous.get('movie')
    for number in (9,10):build_passive(arguments,number)

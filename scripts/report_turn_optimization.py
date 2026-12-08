"""Report completed turning research and append portable evidence to both milestones.

No simulation, controller publication or unfinished-study packaging occurs here.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
STUDY=ROOT/'artifacts/cad_turn_optimization'
SEEDS=(19381,19382)
DIRECTIONS=('left','right')


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def read(path):return json.loads(path.read_text(encoding='utf-8'))
def write(path,value):path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def collect():
    runs={};validation={}
    for direction in DIRECTIONS:
        for seed in SEEDS:
            folder=STUDY/f'{direction}_seed{seed}'
            complete=read(folder/'complete.json');manifest=read(folder/'manifest.json');history=read(folder/'history.json')
            if complete['physics_evaluations']!=25 or len(history)!=25:
                raise ValueError('Each finished run must contain one baseline and24 optimizer evaluations')
            if manifest['random_evaluations']!=12 or manifest['hill_evaluations']!=12 or manifest['seed']!=seed or manifest['direction']!=direction:
                raise ValueError('Unexpected study design')
            if [r['stage'] for r in history]!=['baseline']+['random']*12+['hill']*12:
                raise ValueError('History stage ordering is incomplete')
            runs[(direction,seed)]=(folder,manifest,complete,history)
        folder=STUDY/'validation'/direction
        complete=read(folder/'complete.json')
        if not complete['validation_complete'] or complete.get('hardware_qualified') or complete.get('controller_published'):
            raise ValueError('Expected completed research-only validation')
        selected=read(folder/'selected.json');selected_folder=ROOT/selected['trial']
        if not selected['valid']:raise ValueError('Selected turn failed long validation')
        validation[direction]=dict(folder=folder,complete=complete,selected=selected,
            selected_metrics=read(selected_folder/'metrics.json'),baseline=read(folder/'baseline_summary.json'),
            baseline_metrics=read(folder/'baseline_60s/metrics.json'),candidates=read(folder/'candidates.json'),sensitivity=read(folder/'friction_sensitivity.json'))
        if not (folder/'video_30s/gait.mp4').is_file():raise FileNotFoundError('Completed validation must include its movie')
        movie=read(folder/'video_30s/metrics.json');movie_summary=read(folder/'video_summary.json')
        sign=1 if direction=='left' else -1
        if not (movie_summary['valid'] and not movie['fallen'] and movie['feet_never_inverted']
                and movie['minimum_joint_limit_margin_rad']>=.02 and movie['maximum_body_tilt_deg']<=15
                and movie['foot_lift']['all_feet_lift'] and movie['foot_lift']['complete_cycles']>=3
                and sign*movie['unwrapped_heading_change_deg']>3):
            raise ValueError('The rendered movie does not qualify as a stable walking turn')
        filmed=read(folder/'video_30s/gait.json');chosen=read(selected_folder/'gait.json')
        if any(filmed.get(key)!=chosen.get(key) for key in ('model_id','frequency_hz','joints','trajectory')):
            raise ValueError('Rendered movie does not use the selected turn commands')
    return runs,validation


def plots(runs,validation,out):
    fig,axes=plt.subplots(2,2,figsize=(13,9),layout='constrained')
    for i,direction in enumerate(DIRECTIONS):
        histories=[runs[(direction,s)][3] for s in SEEDS]
        objective=np.array([[r['best_score'] for r in rows] for rows in histories],dtype=float)
        rates=np.array([[r['best_valid_yaw_rate_deg_s'] if r['best_valid_yaw_rate_deg_s'] is not None else np.nan for r in rows] for rows in histories])
        for j,(values,title) in enumerate(((objective,'Best composite score'),(rates,'Yaw rate of score-selected incumbent (deg/s)'))):
            ax=axes[i,j]
            for seed,row in zip(SEEDS,values):ax.plot(range(25),row,alpha=.45,label=f'Seed{seed}')
            # Do not silently discard an unqualified seed when showing error bars.
            valid=np.isfinite(values).all(axis=0);mean=np.mean(values,axis=0);sd=np.std(values,axis=0)
            ax.errorbar(np.arange(25)[valid],mean[valid],yerr=sd[valid],color='black',linewidth=1.5,capsize=2,label='Mean ± population SD (2 seeds)')
            ax.axvline(12.5,color='gray',linestyle='--');ax.set(title=direction.capitalize()+': '+title,xlabel='Evaluation (0 baseline;1–12 random;13–24 hill)')
            ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('Turning research:96 optimizer evaluations +4 baseline evaluations; holdouts excluded')
    fig.savefig(out/'learning_curves.png',dpi=180);plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(13,4),layout='constrained')
    for i,direction in enumerate(DIRECTIONS):
        v=validation[direction]
        comparisons=[(-.25,v['baseline'],v['baseline_metrics'],'Baseline 60s')]
        comparisons += [(offset,row,read(ROOT/row['trial']/'metrics.json'),f"Seed {row['seed']} 60s") for offset,row in zip((0.,.25),v['candidates'])]
        for series,(offset,row,m,label) in enumerate(comparisons):
            values=(row['requested_yaw_rate_deg_s'],m['maximum_body_tilt_deg'],row['path']['maximum_excursion_m'])
            for ax,value in zip(axes,values):ax.bar(i+offset,value,.24,color=('tab:blue','tab:orange','tab:green')[series],label=label if i==0 else None)
    for ax,title in zip(axes,('Requested-direction yaw rate(deg/s)','Maximum body tilt(degrees)','Maximum COM excursion(m)')):
        ax.set(title=title,xticks=[0,1],xticklabels=['Left','Right']);ax.grid(axis='y',alpha=.2);ax.legend()
    fig.suptitle('Long validation: moving turns, not an in-place guarantee');fig.savefig(out/'long_comparison.png',dpi=180);plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(13,6),layout='constrained')
    for ax,direction in zip(axes,DIRECTIONS):
        v=validation[direction]
        cases=[('Baseline',v['folder']/'baseline_60s',v['baseline'],v['baseline_metrics'])]
        for row in v['candidates']:
            label=f"Seed{row['seed']}"+(' (selected)' if row['seed']==v['selected']['seed'] else '')
            cases.append((label,ROOT/row['trial'],row,read(ROOT/row['trial']/'metrics.json')))
        for label,folder,row,metric in cases:
            data=np.genfromtxt(folder/'telemetry.csv',delimiter=',',names=True)
            data=data[data['time_s']>=metric['settle_s']]
            x=data['com_x_m']-data['com_x_m'][0];y=data['com_y_m']-data['com_y_m'][0]
            line,=ax.plot(x,y,label=f"{label}: {row['requested_yaw_rate_deg_s']:.3f}deg/s, excursion{row['path']['maximum_excursion_m']:.3f}m",linewidth=1.4)
            ax.scatter(x[0],y[0],marker='o',s=35,color=line.get_color(),zorder=4)
            ax.scatter(x[-1],y[-1],marker='X',s=65,color=line.get_color(),zorder=5)
        ax.set(title=direction.capitalize()+' requested turn,60s trial',xlabel='COM x relative to post-settle start(m)',ylabel='COM y relative to post-settle start(m)')
        ax.set_aspect('equal',adjustable='datalim');ax.grid(alpha=.25);ax.legend(fontsize=8,loc='best')
    fig.suptitle('Observed turning paths: circle=start, X=end;50Hz COM includes gait oscillation')
    fig.savefig(out/'turn_paths.png',dpi=180);plt.close(fig)


def report(runs,validation,out,audits):
    lines=['# Optimized turning research','',
        'These are baked **forward-sampled research trajectories**, not deployable left/right controller commands. The current sampler would transform a turn again if commanded left/right. No hardware qualification or controller publication is claimed.', '',
        'Budget:96 optimizer physics evaluations (12 random +12 adaptive hill-climb ×2 seeds ×2 directions), plus4 initial baseline evaluations. Invalid IK proposals are separately logged and excluded from the physics budget. Long replay, video and friction sensitivity are separate validation costs.', '',
        'Objective = requested-sign unwrapped yaw rate in degrees/s −10×net centroid translation rate in m/s. Left is positive yaw; right is negative. This weighted score is not pure yaw rate. Invalid scores at or below−1001 are rejection sentinels, not measured performance. Learning curves plot the score and yaw of its selected incumbent separately. Error bars are population standard deviation across only two seeds, not confidence intervals. A yaw point missing in either seed is omitted from the mean/error bar rather than treating failure as zero.', '',
        '| Direction / trial | Selected | Yaw deg/s (requested sign) | Composite score | Tilt deg | Margin rad | All feet lift | Net drift m/s | Path length m | Maximum excursion m | Valid |',
        '|---|---|---:|---:|---:|---:|---|---:|---:|---:|---|']
    for direction in DIRECTIONS:
        v=validation[direction]
        cases=[('baseline',v['baseline'],v['baseline_metrics'],False)]
        cases += [(f"seed {r['seed']}",r,read(ROOT/r['trial']/'metrics.json'),r['seed']==v['selected']['seed']) for r in v['candidates']]
        for label,r,m,selected in cases:
            lines.append(f"| {direction} {label} / 60s | {selected} | {r['requested_yaw_rate_deg_s']:.5f} | {r['score']:.5f} | {m['maximum_body_tilt_deg']:.3f} | {m['minimum_joint_limit_margin_rad']:.5f} | {m['foot_lift']['all_feet_lift']} | {r['net_translation_rate_m_s']:.5f} | {r['path']['centroid_planar_path_length_m']:.4f} | {r['path']['maximum_excursion_m']:.4f} | {r['valid']} |")
    lines+=['','## Speed versus excursion tradeoff','']
    for direction in DIRECTIONS:
        v=validation[direction];chosen=v['selected'];others=[r for r in v['candidates'] if r['seed']!=chosen['seed']]
        lines.append(f"{direction.capitalize()} score-selected seed{chosen['seed']}: {chosen['requested_yaw_rate_deg_s']:.4f}deg/s requested-direction yaw, {chosen['path']['maximum_excursion_m']:.4f}m maximum centroid excursion.")
        for r in others:
            lines.append(f"Alternative seed{r['seed']}: {r['requested_yaw_rate_deg_s']:.4f}deg/s, {r['path']['maximum_excursion_m']:.4f}m excursion; long-trial valid={r['valid']}. "+('This alternative wanders less but was not selected by the declared weighted score.' if r['path']['maximum_excursion_m']<chosen['path']['maximum_excursion_m'] else 'Its excursion is not smaller than the selected candidate.'))
    lines+=['','Choose based on measured motion and task needs; the declared score is not a minimum-excursion objective. Both seed candidates remain available as research evidence.']
    lines+=['','[Relative centroid paths](turn_paths.png) show baseline and both60-second candidates after settling, with equal x/y scale within each panel. Circle marks the start and X the end; yaw labels use the requested direction sign.']
    alternative=validation['right']['folder']/'alternative_seed19382_video_30s'
    if (alternative/'gait.mp4').exists() and (alternative/'metrics.json').exists():
        m=read(alternative/'metrics.json')
        lines+=['',f"[Alternative tighter right-turn movie](../validation/right/alternative_seed19382_video_30s/gait.mp4) shows seed 19382, not the score-selected turn. Its 30-second unwrapped yaw is {m['unwrapped_heading_change_deg']:.3f} degrees and all-foot lift={m['foot_lift']['all_feet_lift']}. This alternative has numeric simulation evidence only; the selected candidate’s exact-CAD audit does not cover it."]
    lines+=['','Reproducibility: [independent optimizer audit](../independent_optimizer_audit.json). Long-run procedure: [validation script](../../../scripts/validate_turning.py). Archived per-study optimizer and physics sources accompany the manifests.']
    lines+=['','Qualification requires correct signed yaw>3degrees, no fall/inverted feet, actual active-joint margin≥0.02rad, body tilt≤15degrees and all-foot lift over at least three complete cycles. Foot lift uses the audited physics-step collision-mesh clearance/unloading tracker; commanded pin lift is not proof.', '',
        'The50Hz centroid path includes gait oscillation. Path length per yaw radian is not a fitted turn radius. Net displacement can hide loops; neither the objective nor these measurements guarantee turning in place. Open-loop cycles do not mean calibrated degrees.', '',
        'All trials use the v4 CAD-constrained model, nominal6V motor envelope,5rad/s target slew,3mm initial sole clearance and5s settling. Nominal foot friction is assumed0.8. Separate0.64/0.96 friction trials retain their own pass/fail outcomes; do not substitute a sensitivity result for nominal performance.', '',
        ('Exact-CAD audit files were supplied and copied under cad_audits; read their scope, sampled phases and completion fields. Their presence alone does not establish a continuous swept-volume or hardware proof.' if audits else 'Full exact-CAD turning/entry audit is pending. Active knee constraints and numeric stability do not replace full-assembly collision and transition checks.'), '',
        'The two-seed random-then-hill sequence is one sequential search design; it is not an independent random-versus-hill benchmark. Forward-gait optimization budgets and results remain separate.']
    lines+=['','## Fixed-gait friction sensitivity','',
        '| Direction | Sliding friction | Requested yaw deg/s | Tilt deg | Valid | Failed gates |',
        '|---|---:|---:|---:|---|---|']
    for direction in DIRECTIONS:
        for row in validation[direction]['sensitivity']:
            mu=row['sliding_friction'];metric_file=validation[direction]['folder']/f'friction_{mu:.2f}_30s/metrics.json'
            tilt=f"{read(metric_file)['maximum_body_tilt_deg']:.3f}" if metric_file.exists() else 'Not available'
            failed=', '.join(name for name,value in row['gates'].items() if not value) or 'None'
            lines.append(f"| {direction} | {mu:.2f} | {row['requested_yaw_rate_deg_s']:.5f} | {tilt} | {row['valid']} | {failed} |")
    timing_rows=[]
    for direction in DIRECTIONS:
        folder=validation[direction]['folder'];summary_file=folder/'timing_summary.json';metric_file=folder/'timing_50hz_60s/metrics.json'
        if summary_file.exists() and metric_file.exists():
            row=read(summary_file);m=read(metric_file)
            failed=', '.join(name for name,value in row['gates'].items() if not value) or 'None'
            timing_rows.append(f"| {direction} | {row['requested_yaw_rate_deg_s']:.5f} | {m['maximum_body_tilt_deg']:.3f} | {row['net_translation_rate_m_s']:.5f} | {row['path']['maximum_excursion_m']:.4f} | {row['valid']} | {failed} |")
    if timing_rows:
        lines+=['','## Separate 50 Hz controller-rate replay','',
            'Same selected commands evaluated with the archived50Hz held-command runner. These60-second checks are not optimizer evaluations or controller deployment. Read timing manifests for exact source and derived-runner hashes.', '',
            '| Direction | Requested yaw deg/s | Tilt deg | Net drift m/s | Maximum excursion m | Valid | Failed gates |',
            '|---|---:|---:|---:|---:|---|---|',*timing_rows]
    (out/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    write(out/'summary.json',dict(optimizer_evaluations=96,baseline_evaluations=4,seeds=list(SEEDS),directions=list(DIRECTIONS),
        validation={d:{k:v for k,v in values.items() if k!='folder'} for d,values in validation.items()},hardware_qualified=False,controller_published=False,cad_audits=[str(p.relative_to(ROOT)) for p in audits]))


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--cad-audit',action='append',default=[])
    args=parser.parse_args();runs,validation=collect() # All six completion gates before writing anything.
    audits=[(ROOT/p).resolve() for p in args.cad_audit]
    for p in audits:
        if not p.is_file() or not p.is_relative_to(ROOT):raise ValueError('Audit must be an existing repository file')
        if read(p).get('scan_complete') is not True:raise ValueError('Supplied CAD audit is not marked scan_complete: '+str(p))
    report_dir=STUDY/'report';report_dir.mkdir(exist_ok=True);plots(runs,validation,report_dir);report(runs,validation,report_dir,audits)
    for number in (9,10):
        parent=ROOT/f'Milestone {number}';out=parent/'corrected_passive_feet';manifest=read(out/'source_manifest.json')
        if manifest['model_id']!='me193-cad-clearance-v4':raise ValueError('Only current v4 packages may be augmented')
        records={r['path']:r for r in manifest['files']}
        for name,r in records.items():
            if sha(out/name)!=r['sha256']:raise ValueError('Existing package changed: '+name)
        def package(source,relative):
            destination=out/'turning/optimized'/relative;destination.parent.mkdir(parents=True,exist_ok=True)
            provenance=source.relative_to(ROOT).as_posix()
            if source==report_dir/'REPORT.md':
                content=source.read_text(encoding='utf-8').replace('](../validation/','](validation/').replace('](../independent_optimizer_audit.json)','](independent_optimizer_audit.json)').replace('](../../../scripts/validate_turning.py)','](sources/validate_turning.py)')
                destination.write_text(content,encoding='utf-8');provenance='Generated portable-link adaptation of '+provenance
            else:shutil.copy2(source,destination)
            name=destination.relative_to(out).as_posix()
            records[name]=dict(path=name,source=provenance,source_sha256=sha(source),sha256=sha(destination),bytes=destination.stat().st_size)
        for p in report_dir.iterdir():
            if p.is_file():package(p,p.name)
        if (STUDY/'independent_optimizer_audit.json').exists():
            package(STUDY/'independent_optimizer_audit.json','independent_optimizer_audit.json')
        if (STUDY/'final_evidence_validation.json').exists():
            package(STUDY/'final_evidence_validation.json','final_evidence_validation.json')
        for (direction,seed),(folder,_,complete,_) in runs.items():
            for name in ('manifest.json','history.json','complete.json','best.json','rejected_proposals.json'):
                if (folder/name).exists():package(folder/name,Path('studies')/folder.name/name)
            for trial in ('baseline_000',complete['best']['trial']):
                for name in ('gait.json','metrics.json'):package(folder/trial/name,Path('studies')/folder.name/trial/name)
            for relative in ('scripts/optimize_turning.py','me193/sim/runner.py','me193/sim/clearance.py','me193/sim/quadruped.py','me193/cad/kinematics.py','me193/shared.py','me193/trajectory.py'):
                source=folder/'sources'/relative
                if source.exists():package(source,Path('studies')/folder.name/'sources'/relative)
        for direction,v in validation.items():
            for p in sorted(v['folder'].rglob('*')):
                if p.is_file() and p.suffix.lower() in ('.json','.png','.mp4','.csv','.md'):
                    package(p,Path('validation')/direction/p.relative_to(v['folder']))
        for i,p in enumerate(audits):package(p,Path('cad_audits')/f'{i}_{p.name}')
        package(Path(__file__).resolve(),'report_script.py')
        package(ROOT/'scripts/validate_turning.py','sources/validate_turning.py')
        package(ROOT/'scripts/finalize_turn_evidence.py','sources/finalize_turn_evidence.py')
        if (ROOT/'docs/turning-optimization.md').exists():package(ROOT/'docs/turning-optimization.md','TURNING_OPTIMIZATION.md')
        if (ROOT/'docs/turning-research.md').exists():package(ROOT/'docs/turning-research.md','EARLIER_TURNING_RESEARCH.md')
        guide=out/'SLIDE_BY_SLIDE.md';content=guide.read_text(encoding='utf-8');marker='## Appendix T2: optimized left/right turning'
        if marker in content:content=content.split(marker)[0].rstrip()+'\n'
        lines=content.splitlines()
        for index,line in enumerate(lines):
            if line.startswith('| 10 | Other goals tried'):
                label=line.split('|')[2].strip()
                lines[index]=f'| 10 | {label} | Appendices T1–T2 | Ready: attempted and optimized turns; research only | 10 |'
        content='\n'.join(lines)+'\n'
        content+='\n\n'+marker+'\n\nUse `turning/optimized/learning_curves.png`, `long_comparison.png` and `REPORT.md`. Then show each direction’s `validation/<direction>/video_30s/gait.mp4`, its frames and motor/centroid plots.96 optimizer evaluations plus4 baselines; two seeds, mean±populationSD. Long holdouts and friction trials are separate. Composite objective and yaw rate are different quantities. Report actual lift, drift/path, tilt, margin and failures. These are baked-forward research trajectories, not controller commands or hardware-qualified turns. Full exact-CAD audit status is explicit in REPORT.md. Supports “Other goals tried”; assign final slide page numbers after arranging the appendix.\n'
        guide.write_text(content,encoding='utf-8');records['SLIDE_BY_SLIDE.md']=dict(path='SLIDE_BY_SLIDE.md',source='Generated by build_milestone_folders.py, add_assignment_research.py and report_turn_optimization.py',sha256=sha(guide),bytes=guide.stat().st_size)
        manifest['files']=list(records.values());write(out/'source_manifest.json',manifest)
        root_manifest=read(parent/'source_manifest.json');root_manifest['files']=[dict(path=p.relative_to(parent).as_posix(),sha256=sha(p)) for p in sorted(parent.rglob('*')) if p.is_file() and p!=parent/'source_manifest.json'];write(parent/'source_manifest.json',root_manifest)
        for r in manifest['files']:
            if sha(out/r['path'])!=r['sha256']:raise ValueError('Final package hash mismatch')
        print('Turning appendix packaged; all assets preserved and hashes verified:',number,len(records))


if __name__=='__main__':main()

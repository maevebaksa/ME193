"""Publish only finalized, independently replayed motor-reserve evidence."""
import hashlib,json,shutil
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward_v2 import assess as assess_forward
from scripts.optimize_reserve_turns import assess as assess_turn


def read(p):return json.loads(p.read_text(encoding='utf-8'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def repo_path(value):
    p=(ROOT/value).resolve()
    if not p.is_relative_to(ROOT):raise ValueError('Evidence must be within repository')
    return p


def checked_trial(path,kind):
    metrics=read(path/'metrics.json');q=read(path/'qualification.json')
    if metrics['model_id']!='me193-cad-mass-v5' or metrics['duration_s']<60:raise ValueError('Need nominal v5 long trial')
    if not q.get('nominal_qualified') or q.get('scope')!='nominal_6v':raise ValueError('Nominal qualification is missing')
    a=assess_forward(metrics) if kind=='forward' else assess_turn(metrics,kind,.15)
    if not a['valid'] or metrics['maximum_body_tilt_deg']>10:raise ValueError('A final motion gate failed')
    r=metrics['stability']['motor_reserve']
    if r['peak_utilization']>.8+1e-9 or r['rms_tracking_deg']>3+1e-9 or r['peak_tracking_deg']>6+1e-9:raise ValueError('Reserve/tracking threshold exceeded')
    if not all(r['gates'].values()) or len(r['joints'])!=10:raise ValueError('All ten motors must pass')
    return metrics


def main():
    study=ROOT/'artifacts/cad_motor_reserve_v1';selection_path=study/'final_selection.json';s=read(selection_path)
    if s.get('finalized') is not True or set(s.get('winners',{}))!={'forward','left','right'}:raise ValueError('Need three finalized qualified winners')
    metrics={}
    for kind,w in s['winners'].items():
        trial=repo_path(w['trial']);movie=repo_path(w['video'])
        if sha(trial/'metrics.json')!=w['metrics_sha256'] or sha(trial/'gait.json')!=w['gait_sha256']:raise ValueError('Selected evidence changed')
        metrics[kind]=checked_trial(trial,kind);video_metrics=checked_trial(movie,kind)
        if read(trial/'gait.json')!=read(movie/'gait.json'):raise ValueError('Movie gait differs')
        for key in ('speed_m_s','unwrapped_heading_change_deg','foot_lift','foot_orientation','minimum_joint_limit_margin_rad','stability'):
            if metrics[kind][key]!=video_metrics[key]:raise ValueError('Rendered physics differs: '+key)
        v=read(movie/'video_validation.json')
        if v.get('physics_differences')!={} or v.get('movie_sha256')!=sha(movie/'gait.mp4'):raise ValueError('Movie verification failed')
        cad=read(repo_path(w['cad_audit']))
        if cad.get('source_sha256')!=sha(trial/'gait.json') or cad.get('phase_samples',0)<8:raise ValueError('CAD proof belongs to another gait or has insufficient samples')
        if any(x.get('hits') or x.get('new_interferences') for x in cad.get('samples',[])):raise ValueError('CAD intersections found')
        for stage in ('commanded_cycle','actual_cycle'):
            if sum(x.get('stage')==stage for x in cad['samples'])!=cad['phase_samples']:raise ValueError('Incomplete CAD sample stage')
    for number in (9,10):
        milestone=ROOT/f'Milestone {number}';out=milestone/'motor_reserve_6v'
        if out.exists():raise ValueError('Preserve published appendix; choose a new version rather than overwrite')
        out.mkdir()
        shutil.copy2(selection_path,out/'final_selection.json')
        for kind,w in s['winners'].items():
            shutil.copytree(repo_path(w['trial']),out/kind/'nominal60')
            shutil.copytree(repo_path(w['video']),out/kind/'video')
            shutil.copy2(repo_path(w['cad_audit']),out/kind/'cad_audit.json')
            if w.get('robustness'):shutil.copytree(repo_path(w['robustness']),out/kind/'robustness')
        if (study/'figures').exists():shutil.copytree(study/'figures',out/'figures')
        for name in ('study_accounting.json','independent_audit.json'):
            if (study/name).exists():shutil.copy2(study/name,out/name)
        for name in ('6v-reserve-study.md','motor-margin-6v.md'):
            shutil.copy2(ROOT/'docs'/name,out/name)
        rows=[]
        for kind,m in metrics.items():
            r=m['stability']['motor_reserve'];speed=f"{m['speed_cm_s']:.3f} cm/s" if kind=='forward' else f"{abs(m['unwrapped_heading_change_deg'])/m['measured_interval_s']:.3f} deg/s"
            rows.append(f"| {kind.title()} | {speed} | {100*r['peak_utilization']:.1f}% | {r['rms_tracking_deg']:.2f} deg | {r['peak_tracking_deg']:.2f} deg |")
        guide=f'''# Milestone {number}: 6 V motor-reserve results

These are the current simulation-qualified walking and turning results. Older speed-only videos remain in `../mass_and_turns_v5` for comparison; they do not pass these motor-reserve constraints. All speeds are simulated, not measured hardware performance.

| Gait | Speed | Peak capacity utilization | Worst motor RMS error | Peak error |
|---|---:|---:|---:|---:|
'''+ '\n'.join(rows)+'''

The fixed limits are utilization <=80% (modeled capacity/demand >=1.25), RMS error <=3 degrees and peak error <=6 degrees, for all ten motors throughout post-settle motion. All selected gaits also pass actual foot lift, joint clearance, upright feet, no fall and no nonfoot ground contact gates. The model remains the estimated 2.534 kg v5 CAD robot with passive bracket-limited feet and grippy pads.

## Quick PowerPoint assets

For each of `forward`, `left`, and `right`:

- `video/gait.mp4`: full simulation movie.
- `video/frame_sequence.png` and `video/one_cycle_sequence.png`: slide-ready frame sequences.
- `nominal60/centroid.png`: COM displacement and speed evidence.
- `nominal60/motor_telemetry.png`: motor positions, speeds and applied torques.
- `nominal60/motor_reserve.png`: unclipped controller demand versus80% of estimated speed-dependent capacity.
- `nominal60/tracking_errors.png`: per-motor tracking errors and peak limits.
- `nominal60/qualification.json`, `metrics.json`, CSVs and `reserve_timeseries.npz`: exact measurements and checks.

The unchanged full URDF, MJCF and mesh model is in [the v5 model folder](../mass_and_turns_v5/model/). Continue to use the v5 mass/CAD/URDF illustrations from [the earlier appendix](../mass_and_turns_v5/START_HERE.md). The optimization plots and source accounting supplied here distinguish qualified speed from failed feasibility trials; rejected candidates are not performance winners.

## What these results do not establish

The servo torque-speed curve and internal PD response are estimates. Capacity is compared against unclipped model feedback effort, not measured load torque or a certified continuous-duty rating. Startup transients are reported separately and are not qualified by the post-settle gates. Exact-solid CAD checking samples discrete poses; it is not a continuous swept-volume or manufacturing-tolerance guarantee. Physical calibration, measured servo tracking/current/temperature, and commissioning remain necessary.

You prepare the PowerPoint and supply your personal title details, physical-robot photos and discussion-board/portfolio posting links. No posting or physical robot operation was performed.
'''
        (out/'START_HERE.md').write_text(guide,encoding='utf-8')
        manifest={p.relative_to(out).as_posix():sha(p) for p in sorted(out.rglob('*')) if p.is_file()}
        (out/'source_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        top=milestone/'START_HERE.md';old=top.read_text(encoding='utf-8')
        top.write_text('## Current 6 V torque-reserve results\n\nStart with [motor_reserve_6v/START_HERE.md](motor_reserve_6v/START_HERE.md) for the constrained gait videos and figures. Earlier fast gaits remain historical speed-only comparisons.\n\n'+old,encoding='utf-8')
    print('Published both motor-reserve milestone appendices')


if __name__=='__main__':main()

"""Add an independently verified timed-command appendix; preserve old evidence."""
import hashlib
import json
from pathlib import Path, PureWindowsPath
import shutil
import sys
import zipfile
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
RECORDED_ROOT=str(ROOT)
sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward_v2 import assess as forward_assess
from scripts.optimize_reserve_turns import assess as turn_assess


def read(p): return json.loads(p.read_text(encoding='utf-8'))
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def path(value):
    original=PureWindowsPath(str(value))
    if original.drive:
        try: value='/'.join(original.relative_to(PureWindowsPath(RECORDED_ROOT)).parts)
        except ValueError: raise ValueError('Recorded absolute path is outside the source workspace')
    p=(ROOT/str(value).replace('\\','/')).resolve()
    if not p.is_relative_to(ROOT): raise ValueError('Evidence must be in the repository')
    return p


def validate_numerical_sensitivity(sm, sq, nominal):
    """Require the recorded variant to change only the integration timestep."""
    if sm.get('timed_command_hypothesis') != sq.get('reference_mode') or sq.get('reference_mode') != 'previous_reference':
        raise ValueError('Sensitivity reference modes disagree')
    protocol = dict(settle_s=5, target_control_interval_s=.02,
                    paddle_slew_rad_s=5, initial_sole_clearance_m=.003)
    if any(sm.get(k) != v or nominal.get(k) != v for k,v in protocol.items()):
        raise ValueError('Sensitivity control protocol differs')
    recorded = {path(k):v for k,v in sq['source_sha256'].items()}
    models = [p for p in recorded if p.name == 'robot.xml']
    if len(models) != 1:
        raise ValueError('Sensitivity must bind exactly one model XML')
    model = models[0]; profile = model.with_name('profile.json')
    required = {model, profile, ROOT/'me193/sim/timed_runner.py', ROOT/'me193/sim/timed_reference.py', ROOT/'me193/sim/motor_reserve.py'}
    if not required.issubset(recorded):
        raise ValueError('Incomplete sensitivity source provenance')
    if sm['model_sha256'] != hashlib.sha256(model.read_text().encode()).hexdigest():
        raise ValueError('Sensitivity model hash does not match metrics')
    if sm['profile_sha256'] != sha(profile) or sha(profile) != sha(ROOT/'models/cad_mass_v5/profile.json'):
        raise ValueError('Sensitivity profile changed')
    variant = ET.parse(model).getroot()
    original = ET.parse(ROOT/'models/cad_mass_v5/robot.xml').getroot()
    if float(variant.find('option').get('timestep')) != .001:
        raise ValueError('Numerical sensitivity must use a 1 ms timestep')
    for tree, directory in ((variant, model.parent), (original, ROOT/'models/cad_mass_v5')):
        compiler = tree.find('compiler')
        compiler.set('meshdir', str((directory/compiler.get('meshdir', '.')).resolve()))
        tree.find('option').attrib.pop('timestep')
    def structure(element):
        return (element.tag, sorted(element.attrib.items()), (element.text or '').strip(), [structure(c) for c in element])
    if structure(variant) != structure(original):
        raise ValueError('Sensitivity changes physics beyond the timestep')
    expected = {p.resolve():sha(p) for p in (ROOT/'models/cad_mass_v5/meshes').glob('*.stl')}
    assets = {(model.parent/k.replace('\\','/')).resolve():v for k,v in sm['asset_sha256'].items()}
    if not expected or assets != expected:
        raise ValueError('Sensitivity mesh identities differ')


def main():
    global RECORDED_ROOT
    study=ROOT/'artifacts/cad_timed_reserve_v2'
    selection=read(study/'final_selection.json')
    RECORDED_ROOT=selection.get('recorded_workspace_root',str(ROOT))
    if not selection.get('finalized') or set(selection['winners'])!={'forward','left','right'}:
        raise ValueError('Need three finalized conditional winners')
    for number in (9,10):
        if (ROOT/f'Milestone {number}/timed_command_6v').exists() or (ROOT/f'dist/ME193-Milestone-{number}-timed-6V.zip').exists():
            raise ValueError('Preserve existing appendices and archives')
    for name in ('study_accounting.json','independent_audit.json'):
        if not (study/name).is_file(): raise ValueError('Missing '+name)
    audit=read(study/'independent_audit.json');accounting=read(study/'study_accounting.json')
    if not audit.get('passed') or not audit.get('complete') or not accounting.get('complete'):
        raise ValueError('Independent review and accounting must be complete')
    if audit.get('formal_physics_evaluations',-1)!=accounting.get('formal_physics_evaluations',-2):
        raise ValueError('Independent formal evaluation counts disagree')
    rows=[]
    for kind,w in selection['winners'].items():
        trial=path(w['trial']); movie=path(w['video'])
        m=read(trial/'metrics.json'); q=read(trial/'qualification.json')
        reviewed=audit['selected_nominal_holdouts'][kind]
        if not reviewed['result']['passed'] or path(reviewed['trial'])!=trial or reviewed['metrics_sha256']!=w['metrics_sha256'] or reviewed['gait_sha256']!=w['gait_sha256'] or reviewed['audit_sha256']!=sha(trial/'independent_motor_audit.json'):
            raise ValueError('Independent review does not bind the selected trial')
        if sha(trial/'metrics.json')!=w['metrics_sha256'] or sha(trial/'gait.json')!=w['gait_sha256']:
            raise ValueError('Selection provenance changed')
        if not q['qualified'] or not q['nominal_qualified'] or q['scope']!='timed_hypothesis_6v' or m['duration_s']<60:
            raise ValueError('Need a nominal 60 s conditional qualification')
        if q['reference_mode']!=m['timed_command_hypothesis']:
            raise ValueError('Reference modes disagree')
        recorded={path(filename) for filename in q['source_sha256']}
        required={trial/'gait.json',ROOT/'me193/sim/timed_runner.py',ROOT/'me193/sim/timed_reference.py',ROOT/'me193/sim/motor_reserve.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json'}
        # The source gait can be the pre-recording input file. Its bytes must
        # match the recorded gait; all other required implementation keys exist.
        required.remove(trial/'gait.json')
        if not required.issubset(recorded): raise ValueError('Incomplete trial provenance')
        if path(q['input_gait']) not in recorded or read(path(q['input_gait']))!=read(trial/'gait.json'):
            raise ValueError('Source gait is not bound to the trial')
        for filename,digest in q['source_sha256'].items():
            if sha(path(filename))!=digest: raise ValueError('Trial source changed: '+filename)
        if m['model_id']!='me193-cad-mass-v5' or m['profile_sha256']!=sha(ROOT/'models/cad_mass_v5/profile.json'):
            raise ValueError('Wrong nominal model profile')
        if m['model_sha256']!=hashlib.sha256((ROOT/'models/cad_mass_v5/robot.xml').read_text().encode()).hexdigest():
            raise ValueError('Wrong model XML')
        expected_assets={p.relative_to(ROOT/'models/cad_mass_v5').as_posix() for p in (ROOT/'models/cad_mass_v5/meshes').glob('*.stl')}
        if {str(Path(f)).replace('\\','/') for f in m['asset_sha256']}!=expected_assets or not expected_assets:
            raise ValueError('Incomplete model asset provenance')
        for filename,digest in m['asset_sha256'].items():
            if sha(ROOT/'models/cad_mass_v5'/filename.replace('\\','/'))!=digest: raise ValueError('Model mesh changed')
        if m['timed_command_hypothesis']!='previous_reference':
            raise ValueError('Primary hypothesis must be explicit and consistent')
        a=forward_assess(m) if kind=='forward' else turn_assess(m,kind,.15)
        if not a['valid'] or m['maximum_body_tilt_deg']>10: raise ValueError('A qualification gate failed')
        vm=read(movie/'metrics.json'); vv=read(movie/'video_validation.json')
        if read(movie/'gait.json')!=read(trial/'gait.json') or vv['physics_differences'] or vv['movie_sha256']!=sha(movie/'gait.mp4'):
            raise ValueError('Video has not been verified against selected commands')
        if vv['fps']<=0 or abs(vv['frames']/vv['fps']-m['duration_s'])>1/vv['fps']:
            raise ValueError('Incomplete decoded video')
        for name in ('frame_sequence.png','one_cycle_sequence.png','decoded_final_frame.png'):
            if not (movie/name).is_file(): raise ValueError('Missing video figure '+name)
        for name in ('centroid.png','motor_telemetry.png','motor_reserve.png','tracking_errors.png'):
            if not (trial/name).is_file(): raise ValueError('Missing trial figure '+name)
        for key in ('duration_s','speed_m_s','unwrapped_heading_change_deg','stability','foot_lift','foot_orientation'):
            if vm[key]!=m[key]: raise ValueError('Video replay differs: '+key)
        cad=read(path(w['cad_audit']))
        cp=read(path(w['cad_audit']).with_name('input_provenance.json'))
        if cp['audit_sha256']!=sha(path(w['cad_audit'])): raise ValueError('CAD audit changed')
        required_cad={trial/n for n in ('gait.json','metrics.json','telemetry.csv','foot_telemetry.csv')}
        required_cad.update(ROOT/n for n in ('models/cad_mass_v5/robot.xml','models/cad_mass_v5/profile.json','models/cad_bracket/manifest.json','models/cad_bracket/profile.json','cad/me193robot.STEP','artifacts/cad_validation/check_full_clearance.py'))
        if {path(filename) for filename in cp['inputs']}!=required_cad:
            raise ValueError('Incomplete CAD input provenance')
        for filename,digest in cp['inputs'].items():
            if sha(path(filename))!=digest: raise ValueError('CAD input changed: '+filename)
        if path(cad['trial_dir'])!=trial:
            raise ValueError('CAD actual-pose check belongs to another trial')
        if cad['source_sha256']!=sha(trial/'gait.json') or cad['phase_samples']<8:
            raise ValueError('CAD check is missing or belongs to another gait')
        if any(s.get('hits') or s.get('new_interferences') for s in cad['samples']):
            raise ValueError('CAD intersections found')
        for stage in ('commanded_cycle','actual_cycle'):
            if sum(s.get('stage')==stage for s in cad['samples'])!=cad['phase_samples']:
                raise ValueError('Incomplete CAD samples')
        sensitivity=path(w['sensitivity'])
        sm=read(sensitivity/'metrics.json'); sq=read(sensitivity/'qualification.json')
        if not sq['qualified'] or sq['scope']!='sensitivity' or sm['duration_s']<60 or sq['reference_mode']!='previous_reference':
            raise ValueError('Selected gait must pass the long numerical sensitivity check')
        if read(sensitivity/'gait.json')!=read(trial/'gait.json'):
            raise ValueError('Numerical check uses another gait')
        sa=forward_assess(sm) if kind=='forward' else turn_assess(sm,kind,.15)
        if not sa['valid'] or sm['maximum_body_tilt_deg']>10:
            raise ValueError('Numerical sensitivity gate failed')
        validate_numerical_sensitivity(sm, sq, m)
        for filename,digest in sq['source_sha256'].items():
            if sha(path(filename))!=digest: raise ValueError('Sensitivity input changed: '+filename)
        r=m['stability']['motor_reserve']
        speed=f"{m['speed_m_s']:.5f} m/s ({m['speed_cm_s']:.3f} cm/s)" if kind=='forward' else f"{abs(m['unwrapped_heading_change_deg'])/m['measured_interval_s']:.4f} deg/s"
        rows.append(f"| {kind.title()} | {speed} | {r['peak_utilization']:.3f} | {r['rms_tracking_deg']:.2f} / {r['peak_tracking_deg']:.2f} |")
    for number in (9,10):
        out=ROOT/f'Milestone {number}/timed_command_6v'
        if out.exists(): raise ValueError('Published appendices are immutable; choose a new version')
        out.mkdir()
        shutil.copy2(study/'final_selection.json',out/'final_selection.json')
        for kind,w in selection['winners'].items():
            shutil.copytree(path(w['trial']),out/kind/'nominal60')
            shutil.copytree(path(w['video']),out/kind/'video')
            shutil.copy2(path(w['cad_audit']),out/kind/'cad_audit.json')
            shutil.copy2(path(w['cad_audit']).with_name('input_provenance.json'),out/kind/'cad_input_provenance.json')
            m=read(path(w['trial'])/'metrics.json')
            calculation=(f"Post-settling measurement from the {m['duration_s']:g} s simulation\n"
                f"Settling time: {m['settle_s']:g} s; actual measured interval: {m['measured_interval_s']:.9f} s\n"
                f"Initial whole-robot COM (m): {m['centroid_start_m']}\nFinal whole-robot COM (m): {m['centroid_end_m']}\n"
                f"Forward COM displacement: {m['forward_displacement_m']:.9f} m\n"
                f"Forward speed = displacement / measured interval = {m['speed_m_s']:.9f} m/s = {m['speed_cm_s']:.6f} cm/s\n"
                f"Unwrapped yaw change: {m['unwrapped_heading_change_deg']:.9f} degrees\n"
                f"Signed yaw rate = yaw change / measured interval = {m['unwrapped_heading_change_deg']/m['measured_interval_s']:.9f} degrees/s\n"
                "Simulated under the previous-reference timed-command hypothesis; not a hardware measurement.\n")
            (out/kind/'SPEED_CALCULATION.txt').write_text(calculation,encoding='utf-8')
            if w.get('sensitivity'): shutil.copytree(path(w['sensitivity']),out/kind/'sensitivity')
        for folder in ('figures','baselines','grid06_baselines','formal','frequency','rescue','paired_refinement'):
            if (study/folder).exists():
                # Preserve compact manifests/curves/data; do not duplicate all
                # source snapshots and per-baseline telemetry into the slides.
                for src in (study/folder).rglob('*'):
                    if src.is_file() and src.suffix in ('.png','.json') and 'sources' not in src.parts:
                        target=out/folder/src.relative_to(study/folder)
                        target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(src,target)
        for rejected in (study/'holdouts').glob('*'):
            proof=rejected/'qualification.json'
            if proof.is_file() and not read(proof)['qualified']:
                dest=out/'rejected_long_trials'/rejected.name;dest.mkdir(parents=True)
                for name in ('metrics.json','gait.json','qualification.json'):
                    shutil.copy2(rejected/name,dest/name)
        selected_sensitivities={path(w['sensitivity']) for w in selection['winners'].values()}
        for alternative in (study/'sensitivities').glob('*'):
            if alternative.resolve() not in selected_sensitivities and (alternative/'qualification.json').is_file():
                dest=out/'alternative_sensitivities'/alternative.name;dest.mkdir(parents=True)
                for name in ('metrics.json','gait.json','qualification.json'):
                    shutil.copy2(alternative/name,dest/name)
        for name in ('study_accounting.json','independent_audit.json','independent_cad_audit.json','independent_sensitivity_audit.json','independent_video_audit.json','independent_export_audit.json','export_status.json','validation_accounting.json','environment.json'):
            if (study/name).exists(): shutil.copy2(study/name,out/name)
        for name in ('servo-command-timing-audit.md','timed-gait-deck-import.md','timed-command-study.md'):
            if (ROOT/'docs'/name).exists(): shutil.copy2(ROOT/'docs'/name,out/name)
        guide=f'''# Milestone {number}: corrected timed-command experiment

This appendix is separate from the original system and its videos in `../mass_and_turns_v5`. No old controller, gait library, calibration, model or result was replaced. These results are conditional simulations using an assumed internal servo reference, not measured robot performance or a demonstrated physical speed ceiling.

| Motion | Sustained 60 s trial result | Peak torque-capacity utilization | Aligned RMS / peak error (degrees) |
|---|---:|---:|---:|
'''+ '\n'.join(rows)+'''

## Ready-to-use figures and movies

Each motion folder contains `video/gait.mp4`, `video/frame_sequence.png`, `video/one_cycle_sequence.png`, and `nominal60/centroid.png`, `motor_telemetry.png`, `motor_reserve.png`, `tracking_errors.png`. The JSON and telemetry files retain the exact numerical evidence. The figures folder explains the tracking correction and compares the reference assumptions. Formal optimizer folders provide learning curves and recorded proposals.

This ZIP is an additive appendix: extract it alongside the existing full milestone download. Use the existing v5 full URDF, link/joint illustrations, mass estimates and CAD images in `../mass_and_turns_v5/model` and its slide guide; geometry has not changed in this study. Mass remains an estimated 2.534 kg with four passive bracket-limited foot pins and grippy pads on all four feet and edges.

## What changed and what stayed fixed

Instead of applying a future endpoint instantly, the separate simulator advances an internal reference over each 20 ms move. Tracking error is evaluated against that reference at the same time; future-endpoint error is also plotted. The primary hypothesis continues from the previous internal reference. A second hypothesis restarts from measured position; its results are retained separately because actual firmware replanning is undocumented.

Nominal motor gains, mass, geometry, 6 V torque-speed estimate and hard thresholds remain unchanged: at most 80% estimated torque capacity, 3 degree RMS and 6 degree peak aligned error for every motor. Foot lift, body contacts, inversion, joint margins, drift and tilt must also pass. Startup is recorded separately and is not qualified. Sequential serial delays and command quantization are not included in these primary trials. CAD checks sample discrete poses, not continuous swept volumes.

## PowerPoint rubric mapping

- Screenshots, moving robot and video: motion video/frame sequences.
- Centroid and speed: centroid plots, metrics and telemetry. Milestone 9: m/s = cm/s / 100. Milestone 10: use cm/s directly. Turning speed is degrees/s and must not be mislabeled cm/s.
- Motor angle, speed and torque versus time: motor telemetry; additional reserve/tracking plots.
- Random search and hill-climber learning curves: formal study figures. Error bars describe between-seed variation, not physical measurement uncertainty. Use exact counts from the study accounting.
- Mass/inertia, collision, limits, FK/IK and full URDF: unchanged v5 model assets and prior slide guide.
- Reference and numerical sensitivities are modeling checks; they do not count as new terrain, damage or locomotion goals unless actually tested.
- Personal title details, physical photos, discussion-board and portfolio posts remain yours to supply. No posting points are claimed.

See the study notes for the measured comparison and remaining limitations. Steam Deck import uses the separate experimental demo package, not the original release gait channel.
'''
        (out/'START_HERE.md').write_text(guide,encoding='utf-8')
        manifest={p.relative_to(out).as_posix():sha(p) for p in sorted(out.rglob('*')) if p.is_file()}
        (out/'source_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        archive=ROOT/f'dist/ME193-Milestone-{number}-timed-6V.zip'
        archive.parent.mkdir(exist_ok=True)
        with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
            for p in sorted(out.rglob('*')):
                if p.is_file(): z.write(p,p.relative_to(ROOT).as_posix())
        with zipfile.ZipFile(archive) as z:
            if z.testzip(): raise ValueError('Archive corruption')
        print(str(out),flush=True)


if __name__=='__main__': main()

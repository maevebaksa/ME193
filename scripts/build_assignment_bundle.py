"""Package corrected-foot evidence and any finalized revised-mass appendix."""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT=Path(__file__).resolve().parents[1]

def package(destination,files,start):
    destination.parent.mkdir(exist_ok=True)
    manifest={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    with zipfile.ZipFile(destination,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as archive:
        archive.writestr('START_HERE.txt',start)
        archive.writestr('SHA256.json',json.dumps(manifest,indent=2)+'\n')
        for p in files:archive.write(p,p.relative_to(ROOT).as_posix())
    with zipfile.ZipFile(destination) as archive:
        if archive.testzip() is not None:raise RuntimeError('Assignment archive verification failed')
    print(f'{destination}: {len(files)} files, {destination.stat().st_size/1e6:.1f} MB')

def main():
    all_files=[];model_ids=set()
    for number in (9,10):
        current=ROOT/f'Milestone {number}/corrected_passive_feet'
        if not (current/'START_HERE.md').exists():raise FileNotFoundError('Build corrected milestone folders first: '+str(current))
        profile=json.loads((current/'model/profile.json').read_text())
        if profile.get('model_id')!='me193-cad-clearance-v4' or not profile.get('knee_clearance_scan_sha256'):
            raise ValueError('Current release requires the corrected CAD knee-clearance model')
        if profile.get('passive_foot_initialization')!='sole_down' or len(profile.get('passive_joints',{}))!=4 or not all(j.get('limited') for j in profile.get('passive_joints',{}).values()):
            raise ValueError('Current release requires the CAD bracket-limited foot model')
        model_ids.add(profile['model_id'])
        files=sorted(p for p in current.rglob('*') if p.is_file())
        start=f'Open Milestone {number}/corrected_passive_feet/START_HERE.md.\nCurrent evidence uses passive feet and CAD-derived knee restrictions. Historical model results remain separately labeled in the repository.\n'
        revised=ROOT/f'Milestone {number}/mass_and_turns_v5'
        if revised.exists():
            selection=ROOT/'artifacts/cad_turn_v2/final_selection.json'
            if not selection.exists() or json.loads(selection.read_text()).get('finalized') is not True:
                raise ValueError('Cannot package an unfinished revised-mass appendix')
            if not (revised/'START_HERE.md').exists():
                raise ValueError('Revised-mass appendix is missing its reading guide')
            files.extend(sorted(p for p in revised.rglob('*') if p.is_file()))
            start=f'Open Milestone {number}/mass_and_turns_v5/START_HERE.md first.\nRevised mass and turn evidence uses model me193-cad-mass-v5. The corrected_passive_feet folder preserves earlier v4 evidence; do not mix model labels or numerical results.\n'
        package(ROOT/f'dist/ME193-Milestone-{number}.zip',files,start);all_files.extend(files)
    if len(model_ids)!=1:raise ValueError('Milestone folders use different models')
    package(ROOT/'dist/ME193-assignment-assets.zip',all_files,
        'Open each milestone mass_and_turns_v5/START_HERE.md first when present; otherwise open corrected_passive_feet/START_HERE.md.\n'
        f'Four passive feet and CAD-derived foot/knee bracket limits; model {next(iter(model_ids))}. All speeds are simulated.\n'
        'You prepare the PowerPoints and supply personal details, physical photos and posting links.\n')

if __name__=='__main__':main()

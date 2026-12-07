"""Package corrected passive-foot assignment evidence, excluding historical results."""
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
    all_files=[]
    for number in (9,10):
        current=ROOT/f'Milestone {number}/corrected_passive_feet'
        if not (current/'START_HERE.md').exists():raise FileNotFoundError('Build corrected milestone folders first: '+str(current))
        files=sorted(p for p in current.rglob('*') if p.is_file())
        start=f'Open Milestone {number}/corrected_passive_feet/START_HERE.md.\nOnly corrected passive-foot evidence is included. Historical rigid-foot results remain in the repository.\n'
        package(ROOT/f'dist/ME193-Milestone-{number}.zip',files,start);all_files.extend(files)
    package(ROOT/'dist/ME193-assignment-assets.zip',all_files,
        'Open Milestone 9/corrected_passive_feet/START_HERE.md and Milestone 10/corrected_passive_feet/START_HERE.md.\nFour feet are freely pinned; model me193-cad-passive-v2. All speeds are simulated.\nYou prepare the PowerPoints and supply personal details, physical photos and posting links.\n')

if __name__=='__main__':main()

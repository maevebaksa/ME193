"""Package selected, real assignment evidence into one downloadable ZIP."""
from pathlib import Path
import hashlib
import json
import zipfile

ROOT=Path(__file__).resolve().parents[1]
SELECTIONS=[
    'models/cad', 'docs/assignment-slide-plan.md', 'docs/cad-assignment-evidence.md',
    'docs/cad-model.md', 'docs/cad-mass-report.md', 'docs/component-mass-sources.md',
    'docs/cad-validation.md', 'docs/cad-multiobjective.md', 'configs/component_masses.json',
    'artifacts/cad_inspection/assembly_preview.png', 'artifacts/cad_inspection/mass_breakdown.png',
    'artifacts/cad_runs/slide_assets', 'artifacts/cad_cartesian_refinement/FINAL_REPORT.md',
    'artifacts/cad_cartesian_refinement/final_report.json',
    'artifacts/cad_cartesian_refinement/final_neighbor_comparison.png',
    'artifacts/cad_cartesian_refinement/finalist_30s',
    'artifacts/cad_cartesian_refinement/support_balanced/trial_01',
    'artifacts/cad_cartesian_optimization/optimization',
    'artifacts/cad_cartesian_straight/optimization', 'artifacts/cad_multiobjective',
    'artifacts/cad_robustness_finalist_098',
    'artifacts/cad_validation/finalist_certification.json',
    'artifacts/cad_validation/final_movie_certification.json',
    'gaits/cad/forward.json', 'gaits/cad/forward-balanced.json',
]


def main():
    destination=ROOT/'dist/ME193-assignment-assets.zip'
    destination.parent.mkdir(exist_ok=True)
    files=[]
    for relative in SELECTIONS:
        path=ROOT/relative
        if not path.exists():raise FileNotFoundError(path)
        files.extend(sorted(path.rglob('*')) if path.is_dir() else [path])
    files=sorted(set(p for p in files if p.is_file()))
    manifest={str(p.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    with zipfile.ZipFile(destination,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as archive:
        archive.writestr('START_HERE.txt',
            'Start with docs/assignment-slide-plan.md and the final gait report.\n'
            'The final video is artifacts/cad_cartesian_refinement/finalist_30s/gait.mp4.\n'
            'URDF and meshes are in models/cad. Speeds are simulated, not hardware measurements.\n'
            'Learning curves include rejected curved candidates; consult each study description.\n'
            'You prepare the PowerPoint decks and supply personal details, physical photos and posting links.\n')
        archive.writestr('SHA256.json',json.dumps(manifest,indent=2)+'\n')
        for path in files:archive.write(path,path.relative_to(ROOT).as_posix())
    with zipfile.ZipFile(destination) as archive:
        if archive.testzip() is not None:raise RuntimeError('Assignment archive verification failed')
    print(f'{destination}: {len(files)} evidence files, {destination.stat().st_size/1e6:.1f} MB')


if __name__=='__main__':main()

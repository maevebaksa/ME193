"""Promote the completed v4 supplementary study only after its evidence agrees."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
STUDY=ROOT/'artifacts/cad_lift_search/cad_filtered_optimizer'


def read(path):return json.loads(path.read_text())
def write(path,value):path.write_text(json.dumps(value,indent=2)+'\n',encoding='utf-8')


def main():
    scan_path=ROOT/'artifacts/cad_validation/v4_extras_final_clearance/entry_clearance.json'
    scan=read(scan_path)
    counts=Counter(row['stage'] for row in scan['samples'])
    if counts!={'CAD_neutral':1,'entry':13,'commanded_cycle':16,'actual_cycle':16}:
        raise ValueError('Wait for the complete 46-pose exact-solid audit: '+str(counts))
    if any(row['hits'] or row['new_interferences'] for row in scan['samples']):
        raise ValueError('CAD audit contains interference')
    source=ROOT/scan['source_gait']
    if hashlib.sha256(source.read_bytes()).hexdigest()!=scan['source_sha256']:
        raise ValueError('CAD source gait changed')
    old=read(ROOT/'models/cad_bracket/manifest.json');new=read(ROOT/'models/cad_clearance/manifest.json')
    if old['components']!=new['components'] or old['links']!=new['links']:
        raise ValueError('CAD geometry differs from audited solid ownership')
    candidate=read(STUDY/'supplementary_candidate.json')
    video=STUDY/'refined_fast_video';validation=read(video/'video_validation.json')
    if candidate['source']['gait']!=read(source) or read(video/'gait.json')!=read(source):
        raise ValueError('CAD, finalist and video commands differ')
    if validation['physics_differences'] or validation['frames']!=900 or not validation['all_feet_lift']:
        raise ValueError('Video verification incomplete')
    if hashlib.sha256((video/'gait.mp4').read_bytes()).hexdigest()!=validation['movie_sha256']:
        raise ValueError('Video changed after decoding verification')
    scan['scan_complete']=True
    scan['verification_note']='All 46 requested exact-solid poses completed; zero unintended intersections. Adjacent knees are independently bounded. Discrete sampling is not continuous swept-volume proof.'
    write(scan_path,scan)
    candidate['full_CAD_clearance_verified']=True
    candidate['CAD_status']=scan['verification_note']
    candidate['CAD_evidence']=str(scan_path.relative_to(ROOT)).replace('\\','/')
    write(STUDY/'supplementary_candidate.json',candidate)
    target=STUDY/'finalist_video'
    prior=STUDY/'prior_stage_22_892/finalist_video'
    if read(target/'gait.json')!=read(video/'gait.json'):
        if not prior.is_dir() or (prior/'gait.mp4').read_bytes()!=(target/'gait.mp4').read_bytes():
            raise ValueError('Preserve the previous movie before replacement')
    shutil.copytree(video,target,dirs_exist_ok=True)
    for script in ('finalize_cad_clear_lift.py','plot_v4_comparisons.py','publish_clearance_choices.py'):
        subprocess.run([sys.executable,str(ROOT/'scripts'/script)],cwd=ROOT,check=True)


if __name__=='__main__':main()

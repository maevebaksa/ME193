"""Verify completed discrete CAD scans and archive the exact validation inputs."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('audit');args=p.parse_args()
    path=ROOT/args.audit;audit=json.loads(path.read_text());source=ROOT/audit['source_gait']
    gait=json.loads(source.read_text());trial=ROOT/audit['trial_dir']
    assert gait['model_id']==audit['model_id']=='me193-cad-mass-v5'
    assert sha(source)==audit['source_sha256']
    assert json.loads((trial/'gait.json').read_text())==gait
    count=max(1,math.ceil(max(abs(gait['trajectory']['frames'][0]['positions'][n]) for n in ('arm_l','arm_r'))/.05))
    stages=Counter(s['stage'] for s in audit['samples']);n=audit['phase_samples']
    assert stages==Counter(CAD_neutral=1,entry=count+1,commanded_cycle=n,actual_cycle=n)
    assert not any(s['hits'] or s['new_interferences'] for s in audit['samples'])
    metrics=json.loads((trial/'metrics.json').read_text())
    assert metrics['minimum_joint_limit_margin_rad']>=.03
    inputs=[source,trial/'metrics.json',trial/'telemetry.csv',trial/'foot_telemetry.csv',
            ROOT/'artifacts/cad_validation/check_full_clearance.py',ROOT/'models/cad_bracket/manifest.json',
            ROOT/'models/cad_mass_v5/profile.json',ROOT/'models/cad_mass_v5/robot.xml',Path(__file__)]
    audit['validation_sources']={f.relative_to(ROOT).as_posix():sha(f) for f in inputs}
    for f in inputs:
        dest=path.parent/'sources'/f.relative_to(ROOT);dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(f.read_bytes())
    audit['scan_complete']=True
    audit['validation_scope']='Discrete exact-solid entry arm poses and one commanded/actual gait cycle; excluded adjacent knee pairs rely on CAD-derived limits and recorded positive joint margins. Not a continuous sweep or validated hardware entry transition.'
    path.write_text(json.dumps(audit,indent=2)+'\n')
    print(json.dumps({'samples':len(audit['samples']),'interferences':0,'scan_complete':True}))

if __name__=='__main__':main()

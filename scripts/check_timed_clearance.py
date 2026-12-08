"""Bind the existing sampled CAD check to exact timed-trial telemetry."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trial',required=True);p.add_argument('--out',required=True)
    a=p.parse_args();trial=Path(a.trial);out=Path(a.out)
    if out.exists(): raise ValueError('Preserve existing clearance checks; use a new directory')
    paths=[trial/n for n in ('gait.json','metrics.json','telemetry.csv','foot_telemetry.csv')]
    paths += [Path(n) for n in ('models/cad_mass_v5/robot.xml','models/cad_mass_v5/profile.json','models/cad_bracket/manifest.json','models/cad_bracket/profile.json','cad/me193robot.STEP','artifacts/cad_validation/check_full_clearance.py')]
    before={str(x):sha(x) for x in paths}
    subprocess.run([sys.executable,'artifacts/cad_validation/check_full_clearance.py',
        '--gait',str(trial/'gait.json'),'--out',str(out),'--phase-samples','8',
        '--trial-dir',str(trial),'--skip-knee-pairs'],check=True)
    if before!={str(x):sha(x) for x in paths}: raise ValueError('CAD inputs changed while checking')
    (out/'input_provenance.json').write_text(json.dumps(dict(inputs=before,audit_sha256=sha(out/'entry_clearance.json')),indent=2)+'\n')

if __name__=='__main__': main()

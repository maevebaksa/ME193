"""Render a fixed v5 gait with the same 50 Hz controls as its validation trial."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.runner import run_trial
from me193.sim.stability import StabilityObserver

ROOT=Path(__file__).resolve().parents[1]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--gait',required=True);p.add_argument('--out',required=True)
    p.add_argument('--duration',type=float,default=30)
    p.add_argument('--no-video',action='store_true',help='Record a physics reference without rendering')
    args=p.parse_args();source=ROOT/args.gait;out=ROOT/args.out
    gait=json.loads(source.read_text())
    if gait['model_id']!='me193-cad-mass-v5':raise ValueError('Requires a v5 gait')
    if out.exists() and any(out.iterdir()):raise ValueError('Preserve existing render evidence')
    out.mkdir(parents=True,exist_ok=True)
    inputs=[source,ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json',ROOT/'me193/sim/runner.py',ROOT/'me193/sim/stability.py',Path(__file__)]
    manifest={'duration_s':args.duration,'settle_s':5,'control_interval_s':.02,'video':not args.no_video,
              'sources':{f.relative_to(ROOT).as_posix():hashlib.sha256(f.read_bytes()).hexdigest() for f in inputs}}
    for f in inputs:
        archived=out/'sources'/f.relative_to(ROOT);archived.parent.mkdir(parents=True,exist_ok=True);archived.write_bytes(f.read_bytes())
    (out/'render_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    result=run_trial(gait,ROOT/'models/cad_mass_v5/robot.xml',duration=args.duration,settle=5,
        record_dir=out,video=not args.no_video,control_interval_s=.02,
        observer=StabilityObserver(settle_s=5,record_path=out/'support.csv'),
        paddle_slew_rad_s=5.,initial_sole_clearance_m=.003)
    print(json.dumps({'speed_cm_s':result['speed_cm_s'],'heading_change_deg':result['unwrapped_heading_change_deg']}))

if __name__=='__main__':main()

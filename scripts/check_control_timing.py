"""Replay fixed gait commands at the Pi's nominal 50 Hz without editing the optimizer runner."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gait',required=True)
    parser.add_argument('--model',default='models/cad_clearance/robot.xml')
    parser.add_argument('--out',required=True)
    parser.add_argument('--duration',type=float,default=60)
    args=parser.parse_args();out=Path(args.out)
    if (out/'metrics.json').exists():raise ValueError('Preserve completed timing trial; choose a fresh output directory')
    out.mkdir(parents=True,exist_ok=True)
    source=Path('me193/sim/runner.py')
    (out/'nominal_runner_at_study.py').write_bytes(source.read_bytes())
    observer=Path('me193/sim/clearance.py');(out/'clearance_at_study.py').write_bytes(observer.read_bytes())
    from me193.sim.runner import run_trial
    gait_path=Path(args.gait);gait=json.loads(gait_path.read_text())
    manifest=dict(source_gait=args.gait,source_gait_sha256=hashlib.sha256(gait_path.read_bytes()).hexdigest(),
                  original_runner_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                  implementation='Native run_trial control_interval_s API; no source rewriting',
                  control_interval_s=.02,physics_interval_s=.002,initial_sole_clearance_m=.003,settle_s=5,
                  scope='Same commands, motor physics and model; only sample-and-hold target timing changes from physics rate to nominal Pi 50 Hz.',
                  limitations='Ideal scheduler timing, no serial jitter or measured internal servo firmware response; not hardware validation.')
    (out/'timing_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    metrics=run_trial(gait,args.model,duration=args.duration,settle=5,record_dir=out,
                            paddle_slew_rad_s=gait['metadata']['target_slew_rad_s'],initial_sole_clearance_m=.003,control_interval_s=.02)
    print(json.dumps({k:metrics[k] for k in ('speed_cm_s','fallen','maximum_heading_error_deg','minimum_joint_limit_margin_rad')}))
    print('all_feet_lift',metrics['foot_lift']['all_feet_lift'])


if __name__=='__main__':main()

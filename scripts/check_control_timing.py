"""Replay fixed gait commands at the Pi's nominal 50 Hz without editing the optimizer runner."""
import argparse
import hashlib
import importlib.util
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
    source=Path('me193/sim/runner.py');code=source.read_text()
    (out/'nominal_runner_at_study.py').write_bytes(source.read_bytes())
    observer=Path('me193/sim/clearance.py');(out/'clearance_at_study.py').write_bytes(observer.read_bytes())
    first="            targets=ik_sampler(max(0,t-settle)) if use_ik else sample(gait,max(0,t-settle))"
    last="            for name,aid in zip(JOINTS,aids):data.ctrl[aid]=targets[name]"
    begin=code.index(first);end=code.index(last,begin)+len(last)
    block=code[begin:end].replace('max_step=paddle_slew_rad_s*model.opt.timestep','max_step=paddle_slew_rad_s*.02')
    replacement="            if t+1e-10>=next_control:\n"+'\n'.join('    '+line for line in block.splitlines())+"\n                next_control+=.02"
    code=code[:begin]+replacement+code[end:]
    code=code.replace('next_frame=0.;next_log=0.','next_frame=0.;next_log=0.;next_control=0.')
    code=code.replace('result=dict(model_id=',"result=dict(target_control_interval_s=.02,model_id=")
    derived=out/'controller_rate_runner.py';derived.write_text(code)
    spec=importlib.util.spec_from_file_location('me193.sim._controller_rate_replay',derived)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    gait_path=Path(args.gait);gait=json.loads(gait_path.read_text())
    manifest=dict(source_gait=args.gait,source_gait_sha256=hashlib.sha256(gait_path.read_bytes()).hexdigest(),
                  original_runner_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                  derived_runner_sha256=hashlib.sha256(derived.read_bytes()).hexdigest(),
                  control_interval_s=.02,physics_interval_s=.002,initial_sole_clearance_m=.003,settle_s=5,
                  scope='Same commands, motor physics and model; only sample-and-hold target timing changes from physics rate to nominal Pi 50 Hz.',
                  limitations='Ideal scheduler timing, no serial jitter or measured internal servo firmware response; not hardware validation.')
    (out/'timing_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    metrics=module.run_trial(gait,args.model,duration=args.duration,settle=5,record_dir=out,
                            paddle_slew_rad_s=gait['metadata']['target_slew_rad_s'],initial_sole_clearance_m=.003)
    print(json.dumps({k:metrics[k] for k in ('speed_cm_s','fallen','maximum_heading_error_deg','minimum_joint_limit_margin_rad')}))
    print('all_feet_lift',metrics['foot_lift']['all_feet_lift'])


if __name__=='__main__':main()

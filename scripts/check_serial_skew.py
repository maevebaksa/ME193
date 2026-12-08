"""Isolated estimated UART serialization replay; never changes production runner."""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys

for name in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[name]='1'
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from me193.sim.stability import StabilityObserver


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',default='artifacts/cad_turn_v2/baselines/right_tight_60s')
    parser.add_argument('--out',default='artifacts/cad_turn_v2/serial_skew/right_tight_60s')
    parser.add_argument('--model',default='models/cad_mass_v5/robot.xml');args=parser.parse_args()
    source=ROOT/args.source;out=ROOT/args.out
    if out.exists() and (out/'metrics.json').exists():raise ValueError('Preserve existing trial')
    out.mkdir(parents=True,exist_ok=True)
    gait=json.loads((source/'gait.json').read_text());reference=json.loads((source/'metrics.json').read_text())
    path=ROOT/'me193/sim/runner.py';code=path.read_text();original=path.read_bytes()
    needle='                for name,aid in zip(JOINTS,aids):data.ctrl[aid]=targets[name]'
    assert code.count(needle)==1
    replacement='''                # Estimated10-byte immediate-move packets,115200baud,8N1.
                leg_order=[n for n in gait['joints'] if n not in ('arm_l','arm_r')]
                for packet_index,name in enumerate(leg_order):
                    serial_pending.append((t+(packet_index+1)*100/115200,aids[JOINTS.index(name)],targets[name]))'''
    code=code.replace(needle,replacement)
    code=code.replace('    next_frame=0.;next_log=0.;next_control=0.','    serial_pending=[]\n    next_frame=0.;next_log=0.;next_control=0.')
    needle='            if stall and no_load:'
    assert code.count(needle)==1
    code=code.replace(needle,'''            still_pending=[]
            for arrival,aid,target in serial_pending:
                if arrival<=t+1e-10:data.ctrl[aid]=target
                else:still_pending.append((arrival,aid,target))
            serial_pending=still_pending
'''+needle)
    (out/'nominal_runner.py').write_bytes(original)
    derived=out/'serial_runner.py';derived.write_text(code,encoding='utf-8')
    order=[n for n in gait['joints'] if n not in ('arm_l','arm_r')]
    manifest=dict(source_gait=str(source/'gait.json'),source_gait_sha256=hashlib.sha256((source/'gait.json').read_bytes()).hexdigest(),
        original_runner_sha256=hashlib.sha256(original).hexdigest(),derived_runner_sha256=hashlib.sha256(derived.read_bytes()).hexdigest(),
        packet_bytes=10,baud=115200,bits_per_byte=10,leg_order=order,
        packet_complete_delay_s={n:(i+1)*100/115200 for i,n in enumerate(order)},
        assumption='Eight immediate leg commands per gait tick; arm is held at its setup target. Packet arrival rounded upward to next physics step. No added force or inertia changes.',
        limitations='Estimated serialization only, not measured USB/OS latency or servo firmware interpolation. First packet also incurs transmission time. Nominal scheduler and torque envelope retained.')
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n',encoding='utf-8')
    spec=importlib.util.spec_from_file_location('me193.sim._serial_skew',derived);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    metrics=module.run_trial(gait,ROOT/args.model,duration=reference['duration_s'],settle=reference['settle_s'],
        record_dir=out,control_interval_s=.02,paddle_slew_rad_s=5.,initial_sole_clearance_m=.003,
        observer=StabilityObserver(settle_s=reference['settle_s'],record_path=out/'support.csv'))
    assert path.read_bytes()==original
    keys=('unwrapped_heading_change_deg','maximum_body_tilt_deg','minimum_joint_limit_margin_rad','fallen')
    comparison={key:dict(nominal=reference[key],serialized=metrics[key]) for key in keys}
    comparison['max_com_excursion_m']=dict(nominal=reference['stability']['max_com_excursion_m'],serialized=metrics['stability']['max_com_excursion_m'])
    comparison['all_feet_lift']=dict(nominal=reference['foot_lift']['all_feet_lift'],serialized=metrics['foot_lift']['all_feet_lift'])
    (out/'comparison.json').write_text(json.dumps(comparison,indent=2)+'\n',encoding='utf-8');print(json.dumps(comparison,indent=2))


if __name__=='__main__':main()

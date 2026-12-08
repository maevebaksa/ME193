"""Matched fixed-command comparisons of held and two timed reference hypotheses."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse,hashlib,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.timed_runner import run_trial as timed_trial
from me193.sim.timed_reference import TimedReserveObserver
from me193.sim.runner import run_trial as held_trial
from me193.sim.motor_reserve import ReserveObserver
from scripts.optimize_reserve_forward_v2 import assess as forward_assess
from scripts.optimize_reserve_turns_v3 import shaped_assess

ROOT=Path(__file__).resolve().parents[1]
CASES={
 'reserve_forward':('forward','artifacts/cad_motor_reserve_v1/candidate_gaits/forward_speed08.json'),
 'legacy_forward':('forward','artifacts/cad_turn_v2/baselines/forward_fast_60s/gait.json'),
 'reserve_right':('right','artifacts/cad_motor_reserve_v1/turns/right_rear_hill/verification_60s/gait.json'),
 'legacy_right':('right','artifacts/cad_turn_v2/studies/right_strict/additional_validation/proposal_0040_60s/gait.json'),
 'reserve_left':('left','artifacts/cad_motor_reserve_v1/candidate_gaits/left_local_best.json'),
 'legacy_left':('left','artifacts/cad_turn_v2/studies/left_strict/additional_validation/proposal_0032_60s/gait.json')}

def write(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def assess(m,motion):return forward_assess(m)if motion=='forward'else shaped_assess(m,motion,.06)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',required=True);p.add_argument('--cases',nargs='+',choices=list(CASES),default=list(CASES))
    p.add_argument('--modes',nargs='+',choices=['held_endpoint','previous_reference','measured_angle'],default=['held_endpoint','previous_reference','measured_angle'])
    args=p.parse_args();out=Path(args.out);model=ROOT/'models/cad_mass_v5/robot.xml'
    sources=[Path(__file__).resolve(),ROOT/'me193/sim/timed_runner.py',ROOT/'me193/sim/timed_reference.py',ROOT/'me193/sim/runner.py',ROOT/'me193/sim/motor_reserve.py',
        ROOT/'me193/sim/stability.py',ROOT/'me193/sim/clearance.py',ROOT/'me193/shared.py',ROOT/'me193/trajectory.py',ROOT/'scripts/optimize_reserve_forward_v2.py',
        ROOT/'scripts/optimize_reserve_turns_v3.py',ROOT/'scripts/optimize_reserve_turns.py',ROOT/'scripts/optimize_turning_v2.py',model,model.with_name('profile.json')]
    sources+=list((model.parent/'meshes').glob('*.stl'))+[ROOT/CASES[name][1]for name in args.cases]
    manifest=dict(cases=args.cases,modes=args.modes,duration_s=25,settle_s=5,control_interval_s=.02,initial_sole_clearance_m=.003,
        model_id='me193-cad-mass-v5',qualification='Timed modes use aligned error; held mode error equals endpoint error. Same physical model/gains/limits.',
        sources={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()for p in sources})
    if(out/'manifest.json').exists():assert json.loads((out/'manifest.json').read_text())==manifest
    write(out/'manifest.json',manifest)
    for path in sources:
        target=out/'sources'/path.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(path.read_bytes())
    rows=[]
    for name in args.cases:
        motion,source=CASES[name];gait=json.loads((ROOT/source).read_text());assert gait['model_id']==manifest['model_id']
        for mode in args.modes:
            folder=out/name/mode
            if(folder/'metrics.json').exists():m=json.loads((folder/'metrics.json').read_text());assert json.loads((folder/'gait.json').read_text())==gait
            elif mode=='held_endpoint':
                m=held_trial(gait,model,duration=25,settle=5,control_interval_s=.02,paddle_slew_rad_s=gait['metadata'].get('target_slew_rad_s',5),
                    initial_sole_clearance_m=.003,record_dir=folder,observer=ReserveObserver(settle_s=5,control_interval_s=.02,record_path=folder/'support.csv'))
            else:
                m=timed_trial(gait,model,duration=25,settle=5,control_interval_s=.02,paddle_slew_rad_s=gait['metadata'].get('target_slew_rad_s',5),
                    initial_sole_clearance_m=.003,reference_mode=mode,record_dir=folder,observer=TimedReserveObserver(settle_s=5,control_interval_s=.02,record_path=folder/'support.csv'))
            a=assess(m,motion);r=m['stability']['motor_reserve'];limiter=max(r['joints'],key=lambda j:r['joints'][j]['peak_utilization'])
            row=dict(case=name,motion=motion,reference_mode=mode,folder=str(folder),qualified=a['valid'],gates=a['gates'],
                speed=m['speed_cm_s']if motion=='forward'else a['signed_yaw_rate_deg_s'],units='cm/s'if motion=='forward'else'degrees/s',
                peak_utilization=r['peak_utilization'],limiting_joint=limiter,aligned_rms_deg=r['rms_tracking_deg'],aligned_peak_deg=r['peak_tracking_deg'],
                endpoint_rms_deg=r.get('endpoint_rms_tracking_deg',r['rms_tracking_deg']),endpoint_peak_deg=r.get('endpoint_peak_tracking_deg',r['peak_tracking_deg']))
            rows.append(row);write(out/'summary.json',dict(complete=False,rows=rows));print(name,mode,row,flush=True)
    write(out/'summary.json',dict(complete=True,rows=rows))

if __name__=='__main__':main()

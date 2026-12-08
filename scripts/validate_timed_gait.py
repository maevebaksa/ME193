"""Separate timed-reference holdout; qualification is conditional on an unidentified servo hypothesis."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from me193.sim.timed_runner import run_trial
from me193.sim.timed_reference import TimedReserveObserver as ReserveObserver
from scripts.optimize_reserve_forward_v2 import assess as forward_assess
from scripts.optimize_reserve_turns import assess as turn_assess


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--gait',required=True);p.add_argument('--kind',choices=['forward','left','right'],required=True)
    p.add_argument('--out',required=True);p.add_argument('--duration',type=float,default=60)
    p.add_argument('--model-dir',default='models/cad_mass_v5');p.add_argument('--video',action='store_true')
    p.add_argument('--reference-mode',choices=['previous_reference','measured_angle'],default='previous_reference')
    p.add_argument('--sensitivity',action='store_true',help='Label a variant check; never certify it as the nominal 6 V result')
    a=p.parse_args();out=Path(a.out)
    if not math.isfinite(a.duration) or a.duration<60:raise ValueError('Final holdouts require at least60 seconds')
    if out.exists():raise ValueError('Use a new output directory to preserve prior evidence')
    source=Path(a.gait);gait=json.loads(source.read_text());model=Path(a.model_dir)
    profile=json.loads((model/'profile.json').read_text())
    if gait['model_id']!=profile['model_id']:raise ValueError('Gait/model identity mismatch')
    nominal=(profile['model_id']=='me193-cad-mass-v5' and
             math.isclose(profile['actuator']['torque_limit_nm'],1.4709975,rel_tol=0,abs_tol=1e-10) and
             math.isclose(profile['actuator']['speed_limit_rad_s'],5.8177642,rel_tol=0,abs_tol=1e-10))
    if not nominal and not a.sensitivity:raise ValueError('Nominal certification requires the frozen v5 6 V curve; label variants --sensitivity')
    if gait.get('metadata',{}).get('target_slew_rad_s')!=5:raise ValueError('Expected explicitly declared5 rad/s target slew')
    paths=[source,model/'robot.xml',model/'profile.json',Path(__file__),ROOT/'me193/sim/runner.py',ROOT/'me193/sim/timed_runner.py',ROOT/'me193/sim/timed_reference.py',ROOT/'scripts/optimize_reserve_forward_v2.py',ROOT/'me193/sim/motor_reserve.py',ROOT/'me193/sim/stability.py',ROOT/'me193/sim/clearance.py',ROOT/'scripts/optimize_reserve_forward.py',ROOT/'scripts/optimize_reserve_turns.py',ROOT/'scripts/optimize_turning_v2.py']
    paths += [ROOT/name for name in ('me193/shared.py','me193/trajectory.py','me193/sim/gaits.py','me193/sim/model.py')]
    paths += sorted(model.rglob('*.stl'))
    hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    out.mkdir(parents=True)
    observer=ReserveObserver(stall_nm=profile['actuator']['torque_limit_nm'],no_load_rad_s=profile['actuator']['speed_limit_rad_s'],record_path=out/'stability.csv')
    metrics=run_trial(gait,model/'robot.xml',duration=a.duration,settle=5,record_dir=out,video=a.video,
        observer=observer,reference_mode=a.reference_mode,control_interval_s=.02,paddle_slew_rad_s=5.,initial_sole_clearance_m=.003)
    assessed=forward_assess(metrics) if a.kind=='forward' else turn_assess(metrics,a.kind,.15)
    assessed['gates']['body_tilt']=metrics['maximum_body_tilt_deg']<=10.
    assessed['gates']['long_holdout']=metrics['duration_s']>=60
    assessed['valid']=all(assessed['gates'].values())
    assessed['search_score']=assessed.pop('score')
    if hashes!={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}:raise ValueError('Sources changed during holdout')
    result=dict(kind=a.kind,input_gait=str(source.resolve()),qualified=assessed['valid'],nominal_qualified=assessed['valid'] and nominal and not a.sensitivity,
        scope='sensitivity' if a.sensitivity else 'timed_hypothesis_6v',reference_mode=a.reference_mode,assessment=assessed,source_sha256=hashes,
        note='Conditional on the stated unidentified timed-reference hypothesis. Fixed original PD gains and estimated 6 V envelope; not firmware identification or hardware/thermal/startup qualification.')
    (out/'qualification.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    values=np.asarray(observer.rows)
    # Use the actual model timestep, including1ms sensitivity variants.
    import mujoco
    actual_dt=mujoco.MjModel.from_xml_path(str(model/'robot.xml')).opt.timestep
    time=observer.previous_time-(len(values)-1)*actual_dt+np.arange(len(values))*actual_dt
    np.savez_compressed(out/'reserve_timeseries.npz',time_s=time,values=values,names=np.array(observer.names),
        endpoint_errors_rad=np.asarray(observer.endpoint_errors),channels=np.array(['raw_pd_nm','applied_nm','available_nm','error_rad','actual_rad_s','requested_rad_s','utilization','enforced_nm']))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(5,2,figsize=(13,13),layout='constrained',sharex=True)
    for i,(name,ax) in enumerate(zip(observer.names,axes.flat)):
        ax.plot(time,np.abs(values[:,0,i]),lw=.6,label='Unclipped PD demand')
        ax.plot(time,.8*values[:,2,i],lw=.6,label='80% estimated capacity')
        ax.set(title=name,ylabel='Torque (N m)');ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=7)
    axes[-1,0].set_xlabel('Trial time (s)');axes[-1,1].set_xlabel('Trial time (s)')
    fig.suptitle('6 V reserve: demand must remain below80% of speed-dependent capacity')
    fig.savefig(out/'motor_reserve.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(5,2,figsize=(13,13),layout='constrained',sharex=True)
    for i,(name,ax) in enumerate(zip(observer.names,axes.flat)):
        ax.plot(time,np.rad2deg(np.asarray(observer.endpoint_errors)[:,i]),lw=.4,alpha=.45,label='Future endpoint error')
        ax.plot(time,np.rad2deg(values[:,3,i]),lw=.6,label='Time-aligned error')
        ax.axhline(6,c='r',ls='--',lw=.7);ax.axhline(-6,c='r',ls='--',lw=.7)
        rms=metrics['stability']['motor_reserve']['joints'][name]['rms_tracking_deg']
        ax.set(title=f'{name}: RMS {rms:.2f} degrees',ylabel='Tracking error (degrees)');ax.grid(alpha=.2)
    axes[-1,0].set_xlabel('Trial time (s)');axes[-1,1].set_xlabel('Trial time (s)')
    axes[0,0].legend(fontsize=7)
    fig.suptitle('Timed reference tracking: RMS limit 3 degrees, peak limit 6 degrees')
    fig.savefig(out/'tracking_errors.png',dpi=150);plt.close(fig)
    print(json.dumps({'qualified':result['qualified'],'failed_gates':[k for k,v in assessed['gates'].items() if not v],
        'speed_cm_s':metrics['speed_cm_s'],'yaw_deg_s':metrics['unwrapped_heading_change_deg']/metrics['measured_interval_s']}),flush=True)


if __name__=='__main__':main()

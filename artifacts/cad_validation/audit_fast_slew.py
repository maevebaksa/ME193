"""Target-only sensitivity audit; does not change actuator physics or nominal files."""
import inspect,json
from pathlib import Path
import numpy as np
from me193.shared import sample_gait
from me193.sim.quadruped import make_quadruped_gait

ROOT=Path(__file__).resolve().parents[2]
source=ROOT/'artifacts/cad_speed_diagnosis/actuator_sensitivity/trials/large_fast_lift_nominal/gait.json'
base=json.loads(source.read_text());profile=json.loads((ROOT/'models/cad_bracket/profile.json').read_text())
allowed=set(inspect.signature(make_quadruped_gait).parameters)
kwargs={k:v for k,v in base['metadata'].items() if k in allowed}
kwargs.update(phase_offsets=base['metadata']['leg_phase_cycles'],frame_count=len(base['trajectory']['frames']))
results=[]
for stroke,frequency in ((.09,.8),(.12,1.2)):
    gait=make_quadruped_gait(profile,**dict(kwargs,stroke_m=stroke,frequency_hz=frequency))
    if stroke==.09:
        assert gait['trajectory']==base['trajectory']
    names=list(gait['joints']);dt=.002;period=1/frequency
    times=np.arange(0,10*period,dt)
    raw=np.array([[sample_gait(gait,float(t))[n] for n in names] for t in times])
    # Only full repeated steady cycles after two startup cycles are summarized.
    motion=times>=2*period;legmask=np.array([not n.startswith('arm_') for n in names])
    result=dict(stroke_m=stroke,frequency_hz=frequency,model_id=gait['model_id'],raw_requested_peak_rad_s=dict(zip(names,np.max(abs(np.diff(raw,axis=0))/dt,axis=0).tolist())),rates=[])
    for cap in (3.,5.,5.8177642,8.,100.):
        limited=raw[0].copy();clipping=[];errors=[]
        for target in raw:
            delta=target-limited;clipping.append(abs(delta)>cap*dt+1e-12)
            limited+=np.clip(delta,-cap*dt,cap*dt);errors.append(target-limited)
        clipping=np.array(clipping)[motion];errors=np.array(errors)[motion]
        result['rates'].append(dict(cap_rad_s=cap,any_leg_clipped_fraction=float(np.mean(np.any(clipping[:,legmask],axis=1))),
            joint_clipped_fraction=dict(zip(names,np.mean(clipping,axis=0).tolist())),
            maximum_target_tracking_error_rad=dict(zip(names,np.max(abs(errors),axis=0).tolist()))))
    results.append(result)
out=ROOT/'artifacts/cad_validation/fast_target_slew_audit.json';out.write_text(json.dumps(results,indent=2))
for result in results:
    print(result['stroke_m'],result['frequency_hz'],'raw peak',max(result['raw_requested_peak_rad_s'].values()))
    for entry in result['rates']:print(entry['cap_rad_s'],entry['any_leg_clipped_fraction'],max(entry['maximum_target_tracking_error_rad'].values()))

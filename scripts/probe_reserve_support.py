"""Single labeled support-centering hypothesis, not an optimization result."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward import make_gait,assess,DEFAULTS
from me193.sim.motor_reserve import ReserveObserver
from me193.sim.runner import run_trial
out=ROOT/'artifacts/cad_motor_reserve_v1/support_center_probe'
if out.exists():raise ValueError('Preserve previous probe')
out.mkdir()
profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
parameters=dict(DEFAULTS,front_x_m=.21,rear_x_m=-.12,stance_z_m=-.20,frequency_hz=.15,
    duty_factor=.82,stroke_m=.015,lift_m=.035,weight_shift_x_m=.03,weight_shift_roll_rad=.06,arm_angle=-.6)
sources=[Path(__file__),ROOT/'scripts/optimize_reserve_forward.py',ROOT/'me193/sim/motor_reserve.py',ROOT/'me193/sim/runner.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json']
hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
gait=make_gait(profile,parameters)
metrics=run_trial(gait,ROOT/'models/cad_mass_v5/robot.xml',duration=32,settle=5,
    control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,observer=ReserveObserver())
result=dict(parameters=parameters,gait=gait,metrics=metrics,invalid_ik=False,**assess(metrics),source_sha256=hashes,formal_optimizer_calls=0)
(out/'probe.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
if hashes!={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}:raise ValueError('Source changed during probe')
print(result['valid'],metrics['stability']['motor_reserve']['peak_utilization'],[k for k,v in result['gates'].items() if not v],flush=True)

"""One explicit deeper-stance refinement of the all-foot-lift support probe."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward import make_gait,assess
from me193.sim.motor_reserve import ReserveObserver
from me193.sim.runner import run_trial
out=ROOT/'artifacts/cad_motor_reserve_v1/support_refine_probe'
if out.exists():raise ValueError('Preserve previous probe')
out.mkdir()
source=ROOT/'artifacts/cad_motor_reserve_v1/support_center_probe/probe.json'
parameters=dict(json.loads(source.read_text())['parameters'],rear_x_m=-.14,stance_z_m=-.215,stroke_m=.025,lift_m=.03)
profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
sources=[source,Path(__file__),ROOT/'scripts/optimize_reserve_forward.py',ROOT/'me193/sim/motor_reserve.py',ROOT/'me193/sim/runner.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json']
hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
gait=make_gait(profile,parameters)
metrics=run_trial(gait,ROOT/'models/cad_mass_v5/robot.xml',duration=32,settle=5,control_interval_s=.02,
    paddle_slew_rad_s=5,initial_sole_clearance_m=.003,observer=ReserveObserver())
result=dict(parameters=parameters,gait=gait,metrics=metrics,invalid_ik=False,**assess(metrics),source_sha256=hashes,formal_optimizer_calls=0)
(out/'probe.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
if hashes!={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}:raise ValueError('Source changed during probe')
print(result['valid'],metrics['stability']['motor_reserve']['peak_utilization'],[k for k,v in result['gates'].items() if not v],flush=True)

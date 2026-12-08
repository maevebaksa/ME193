"""Three labeled high-lift hypotheses, separate from formal optimizer counts."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.optimize_reserve_forward import make_gait,assess
from me193.sim.motor_reserve import ReserveObserver
from me193.sim.runner import run_trial

out=ROOT/'artifacts/cad_motor_reserve_v1/front_lift_probes'
if out.exists():raise ValueError('Preserve previous probe results')
out.mkdir()
seed=ROOT/'artifacts/cad_motor_reserve_v1/forward/formal_v1/hillclimb_19401/proposal_0000.json'
original=json.loads(seed.read_text())['parameters']
profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
sources=[seed,Path(__file__),ROOT/'scripts/optimize_reserve_forward.py',ROOT/'me193/sim/motor_reserve.py',ROOT/'me193/sim/runner.py',ROOT/'models/cad_mass_v5/robot.xml',ROOT/'models/cad_mass_v5/profile.json']
hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
(out/'manifest.json').write_text(json.dumps(dict(hypothesis='Front feet remain loaded despite ample motor reserve; increase lift and move front contact toward knee.',formal_optimizer_calls=0,sources=hashes),indent=2)+'\n')
for i,(lift,front) in enumerate(((.035,original['front_x_m']),(.035,.19),(.045,.20))):
    parameters=dict(original,lift_m=lift,front_x_m=front,frequency_hz=.18)
    try:gait=make_gait(profile,parameters)
    except ValueError as e:
        (out/f'probe_{i}.json').write_text(json.dumps(dict(parameters=parameters,invalid_ik=True,error=str(e)),indent=2)+'\n');continue
    metrics=run_trial(gait,ROOT/'models/cad_mass_v5/robot.xml',duration=28,settle=5,
        control_interval_s=.02,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,observer=ReserveObserver())
    result=dict(parameters=parameters,gait=gait,metrics=metrics,invalid_ik=False,**assess(metrics))
    (out/f'probe_{i}.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(i,result['valid'],metrics['stability']['motor_reserve']['peak_utilization'],[k for k,v in result['gates'].items() if not v],flush=True)
if hashes!={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}:raise ValueError('Source changed during probe batch')

"""Deterministic cadence probes around the narrowly failing supported bare seed."""
import os
os.environ.setdefault('OMP_NUM_THREADS','1');os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import importlib.util,json,hashlib,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
p=Path(__file__).with_name('support_stage_driver.py');spec=importlib.util.spec_from_file_location('support_stage',p);stage=importlib.util.module_from_spec(spec);spec.loader.exec_module(stage)
from scripts.bare_leg_sim import run_trial
from scripts.optimize_bare_leg import assess
from scripts.optimize_foot_catch import write
out=ROOT/'artifacts/bare_leg_research/support_cadence_v1'
if (out/'manifest.json').exists():raise ValueError('Existing output preserved')
source=json.loads((ROOT/'gaits/forward120/supported-crawl.json').read_text())
write(out/'manifest.json',dict(method='deterministic cadence sensitivity around sway seed',cadence_factors=[.9,.8],source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),builder_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),runner_sha256=hashlib.sha256((ROOT/'scripts/bare_leg_sim.py').read_bytes()).hexdigest(),gates='Same unchanged assessment as optimizer',scale=1,mu=.6))
results=[]
for factor in (.9,.8):
 params=dict(frequency=source['frequency_hz']*.25*factor,transfer=0.,sway=.004,stride=1.)
 gait=stage.build(source,params);label=f'cadence{round(factor*100)}';folder=out/label
 write(folder/'gait.json',gait);print('PROBE',label,flush=True)
 m=run_trial(gait,foot_mode='bare',duration=3+2.005/gait['frequency_hz'],scale=1.,mu=.6,timestep=.001,record_dir=folder)
 r=dict(label=label,parameters=params,metrics=m,effective_frequency_hz=gait['frequency_hz'],cycle_period_s=1/gait['frequency_hz'],**assess(m));results.append(r);write(folder/'result.json',r);write(out/'results.json',results)
 print('RESULT',label,r['qualified'],r['speed_cm_s'],m['torque_utilization_peak'],flush=True)
write(out/'complete.json',dict(complete=True,results=results))

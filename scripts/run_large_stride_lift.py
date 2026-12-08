"""Deterministic large-step/frequency lift sweep under unchanged v3 motor physics."""
from pathlib import Path
import sys,json,hashlib
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_lift_screen import qualifies
from scripts.run_quadruped_study import qualifies as direction_qualifies,write

def main():
 out=Path('artifacts/cad_lift_search/large_stride');out.mkdir(exist_ok=True);profile=json.loads(Path('models/cad_bracket/profile.json').read_text());seed=json.loads(Path('artifacts/cad_lift_search/final_selection.json').read_text())['winner']['source']['parameters'];hashes={}
 for source,name in [('me193/sim/runner.py','runner_at_study.py'),('me193/sim/clearance.py','clearance_at_study.py'),('me193/sim/quadruped.py','generator_at_study.py')]:b=Path(source).read_bytes();(out/name).write_bytes(b);hashes[source]=hashlib.sha256(b).hexdigest()
 write(out/'manifest.json',dict(sources=hashes,initial_sole_clearance_m=.003,model_id=profile['model_id'],base_parameters=seed,nominal_motor_physics='6V unchanged',seed_cap=5.,sweep_cap=5.,sweep_strokes_m=[.03,.06,.09,.12],sweep_frequencies_hz=[.375,.6,.9,1.2]))
 params=dict(seed,stroke_m=.09,frequency_hz=.8);g=make_quadruped_gait(profile,**params);g['metadata'].update(target_slew_rad_s=5.,paddle_slew_rad_s=5.);checks={}
 for t in(30,60):
  folder=out/f'seed_{t}s'
  if(folder/'metrics.json').exists():m=json.loads((folder/'metrics.json').read_text())
  else:m=run_trial(g,'models/cad_bracket/robot.xml',duration=t,settle=5,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,record_dir=folder)
  checks[str(t)]=m;print('seed',t,m['speed_cm_s'],qualifies(m),m['foot_lift']['all_feet_lift'],flush=True)
 write(out/'seed_verification.json',dict(source=dict(parameters=params,gait=g,cap_rad_s=5),metrics=checks,qualified=all(qualifies(m)for m in checks.values())))
 results=[]
 for i,stroke in enumerate((.03,.06,.09,.12)):
  for j,freq in enumerate((.375,.6,.9,1.2)):
   params=dict(seed,stroke_m=stroke,frequency_hz=freq);path=out/f'sweep_{i}_{j}.json'
   if path.exists():r=json.loads(path.read_text())
   else:
    try:
     g=make_quadruped_gait(profile,**params);g['metadata'].update(target_slew_rad_s=5.,paddle_slew_rad_s=5.);m=run_trial(g,'models/cad_bracket/robot.xml',duration=24,settle=4,paddle_slew_rad_s=5,initial_sole_clearance_m=.003);r=dict(parameters=params,gait=g,cap_rad_s=5.,metrics=m,qualified=qualifies(m),direction_qualified=direction_qualifies(m)and m['feet_never_inverted'],invalid=False)
    except ValueError as e:r=dict(parameters=params,invalid=True,error=str(e))
    write(path,r)
   results.append(r);print('grid',stroke,freq,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),r.get('direction_qualified'),r.get('error'),flush=True)
 write(out/'sweep_summary.json',results)
if __name__=='__main__':main()

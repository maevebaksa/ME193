"""Compare linear stance and crawl order with matched arm positions."""
from pathlib import Path
import sys,json,hashlib
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_lift_screen import qualifies,score
from scripts.run_quadruped_study import write
out=Path('artifacts/cad_lift_search/linear_screen');out.mkdir(exist_ok=True);p=json.loads(Path('models/cad_bracket/profile.json').read_text());seed=json.loads(Path('artifacts/cad_lift_search/screen_10.json').read_text())['parameters'];results=[];sources={}
for source,name in [('me193/sim/runner.py','runner_at_study.py'),('me193/sim/clearance.py','clearance_at_study.py'),('me193/sim/quadruped.py','generator_at_study.py')]:b=Path(source).read_bytes();(out/name).write_bytes(b);sources[source]=hashlib.sha256(b).hexdigest()
write(out/'manifest.json',dict(sources=sources,duration_s=24,settle_s=4,initial_sole_clearance_m=.003,criterion='actual2mm+unloaded40ms everyfoot in90%cycles'))
orders=[None,dict(fl=0.,rl=.25,fr=.5,rr=.75)]
cases=[]
for order in orders:
 for arm in (0.,-.6):
  for frequency in (.18,.3):
   params=dict(seed,frequency_hz=frequency,stance_profile='linear',phase_offsets=order,arm_pose={'arm_l':arm,'arm_r':arm});cases.append(params)
for i,params in enumerate(cases):
 path=out/f'trial_{i:02d}.json'
 if path.exists():r=json.loads(path.read_text())
 else:
  try:
   g=make_quadruped_gait(p,**params);g['metadata'].update(target_slew_rad_s=4.,paddle_slew_rad_s=4.);m=run_trial(g,'models/cad_bracket/robot.xml',duration=24,settle=4,paddle_slew_rad_s=4,initial_sole_clearance_m=.003,record_dir=out/f'trial_{i:02d}');r=dict(parameters=params,cap_rad_s=4.,gait=g,metrics=m,score=score(m),qualified=qualifies(m),invalid=False)
  except ValueError as e:r=dict(parameters=params,invalid=True,error=str(e))
  write(path,r)
 results.append(r);print(i,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),{leg:round(v['cycle_fraction'],3)for leg,v in r.get('metrics',{}).get('foot_lift',{}).get('legs',{}).items()},r.get('error'),flush=True)
write(out/'summary.json',results)

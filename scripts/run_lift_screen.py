"""Measure genuine unloaded foot clearance before optimizing lift gaits."""
from pathlib import Path
import sys,json,hashlib,copy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial
from scripts.run_quadruped_study import qualifies as base_qualifies,write

def qualifies(m):return base_qualifies(m)and m['feet_never_inverted']and m['foot_lift']['all_feet_lift']
def score(m):
 legs=list(m['foot_lift']['legs'].values());fractions=[l['cycle_fraction']for l in legs];clearance=min(max(0.,l['maximum_clearance_m'])for l in legs)
 return min(fractions)+.05*sum(fractions)+.2*min(clearance/.002,1.)+m['phase_aligned_base_speed_m_s']-10*(m['fallen']or not m['feet_never_inverted'])-100*max(0.,.02-m['minimum_joint_limit_margin_rad'])

def main():
 out=Path('artifacts/cad_lift_search');out.mkdir(exist_ok=True);profile=json.loads(Path('models/cad_bracket/profile.json').read_text());sources={}
 for source,name in [('me193/sim/runner.py','runner_at_study.py'),('me193/sim/clearance.py','clearance_at_study.py'),('me193/sim/quadruped.py','generator_at_study.py')]:
  b=Path(source).read_bytes();(out/name).write_bytes(b);sources[source]=hashlib.sha256(b).hexdigest()
 write(out/'manifest.json',dict(model_id=profile['model_id'],sources=sources,initial_sole_clearance_m=.003,duration_s=22,settle_s=4,criterion='Every foot >=2mm actual mesh clearance and<0.1N continuously>=40ms in>=90% complete cycles',unchanged_motor_envelope='6V',arm_geometry='arm_geometry/entry_clearance.json'))
 cases=[]
 for rear in (-.08,-.12):
  for arm in (0.,-.6):cases.append(dict(frequency_hz=.25,stroke_m=.03,lift_m=.05,duty_factor=.75,front_x_m=.17,rear_x_m=rear,stance_z_m=-.18,arm_pose={'arm_l':arm,'arm_r':arm},pattern='crawl',cap=3.))
 for pattern in ('crawl','trot'):
  for cap in (3.,4.,5.):cases.append(dict(frequency_hz=.30,stroke_m=.04,lift_m=.06,duty_factor=.75 if pattern=='crawl' else .65,front_x_m=.17,rear_x_m=-.12,stance_z_m=-.19,arm_pose={'arm_l':-.6,'arm_r':-.6},pattern=pattern,cap=cap))
 for lift in (.04,.065):
  for freq in (.18,.4):cases.append(dict(frequency_hz=freq,stroke_m=.025,lift_m=lift,duty_factor=.78,front_x_m=.17,rear_x_m=-.12,stance_z_m=-.19,arm_pose={'arm_l':-.6,'arm_r':-.6},pattern='crawl',cap=4.))
 results=[]
 for i,raw in enumerate(cases):
  params=dict(raw);cap=params.pop('cap');folder=out/f'screen_{i:02d}';path=out/f'screen_{i:02d}.json'
  if path.exists():r=json.loads(path.read_text())
  else:
   try:
    g=make_quadruped_gait(profile,**params);g['metadata'].update(target_slew_rad_s=cap,paddle_slew_rad_s=cap,arm_pose=params['arm_pose']);m=run_trial(g,'models/cad_bracket/robot.xml',duration=22,settle=4,paddle_slew_rad_s=cap,initial_sole_clearance_m=.003,record_dir=folder);r=dict(parameters=params,cap_rad_s=cap,gait=g,metrics=m,score=score(m),qualified=qualifies(m),invalid=False)
   except ValueError as e:r=dict(parameters=params,cap_rad_s=cap,invalid=True,error=str(e))
   write(path,r)
  results.append(r);print(i,r.get('metrics',{}).get('speed_cm_s'),r.get('qualified'),{leg:round(v['cycle_fraction'],3)for leg,v in r.get('metrics',{}).get('foot_lift',{}).get('legs',{}).items()},r.get('error'),flush=True)
 write(out/'screening_summary.json',results)
if __name__=='__main__':main()

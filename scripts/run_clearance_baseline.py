"""Manually chosen, rounded gait parameters for the corrected Milestone 9 baseline."""
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.quadruped import make_quadruped_gait
from me193.sim.runner import run_trial


def main():
    study=Path('artifacts/cad_lift_search/cad_filtered_optimizer')
    if any((study/f'baseline_{duration}s/metrics.json').exists() for duration in (30,60)):
        raise ValueError('Preserve completed baseline and source archives; use a new study for changed inputs')
    profile=json.loads(Path('models/cad_clearance/profile.json').read_text())
    params=dict(frequency_hz=.4,stroke_m=.06,lift_m=.04,duty_factor=.8,
                front_x_m=.17,rear_x_m=-.20,stance_z_m=-.20,arm_pose={'arm_l':0.,'arm_r':0.},
                stance_profile='linear',phase_offsets={'fl':0.,'rl':.25,'fr':.5,'rr':.75},
                weight_shift_x_m=.02,weight_shift_roll_rad=.01,weight_shift_lead_cycles=.04)
    gait=make_quadruped_gait(profile,**params)
    gait['id']='clearance-manual-baseline';gait['name']='Hand-coded baseline · 60 mm / 0.4 Hz'
    gait['metadata'].update(target_slew_rad_s=5.,paddle_slew_rad_s=5.,parameter_selection='Manually selected rounded parameters; not an optimizer result')
    inputs={'parameters':params,'cap_rad_s':5.,'initial_sole_clearance_m':.003,'settle_s':5.,'model_id':profile['model_id']}
    archive=study/'baseline_sources';archive.mkdir(parents=True,exist_ok=True)
    hashes={}
    for filename in ('runner.py','clearance.py','quadruped.py'):
        source=Path('me193/sim')/filename;contents=source.read_bytes()
        (archive/filename).write_bytes(contents);hashes[str(source)]=hashlib.sha256(contents).hexdigest()
    inputs['source_hashes']=hashes
    (archive/'manifest.json').write_text(json.dumps(inputs,indent=2)+'\n')
    for duration in (30,60):
        out=study/f'baseline_{duration}s'
        metrics=run_trial(gait,'models/cad_clearance/robot.xml',duration=duration,settle=5,record_dir=out,
                          paddle_slew_rad_s=5,initial_sole_clearance_m=.003)
        print(duration,metrics['speed_cm_s'],metrics['fallen'],metrics['foot_lift']['all_feet_lift'],flush=True)


if __name__=='__main__':main()

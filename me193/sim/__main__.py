import argparse
import json
from pathlib import Path
from .model import write_models
from .gaits import make_gait
from .runner import run_trial
from .optimize import run_study

def main():
    p=argparse.ArgumentParser(description='ME193 MuJoCo model and gait laboratory')
    sub=p.add_subparsers(dest='command',required=True)
    m=sub.add_parser('model');m.add_argument('--spec');m.add_argument('--out',default='models')
    r=sub.add_parser('run');r.add_argument('--gait');r.add_argument('--pattern',choices=['trot','pace','bound','walk'],default='trot');r.add_argument('--model',default='models/robot.xml');r.add_argument('--out',default='artifacts/baseline');r.add_argument('--duration',type=float,default=8);r.add_argument('--video',action='store_true');r.add_argument('--ik',action='store_true');r.add_argument('--environment',choices=['flat','wind','obstacles'],default='flat');r.add_argument('--disabled-motor')
    o=sub.add_parser('optimize');o.add_argument('--model',default='models/robot.xml');o.add_argument('--out',default='artifacts/optimization');o.add_argument('--iterations',type=int,default=30);o.add_argument('--seeds',type=int,nargs='+',default=[0,1,2]);o.add_argument('--duration',type=float,default=6);o.add_argument('--energy-weight',type=float,default=0);o.add_argument('--impact-weight',type=float,default=0);o.add_argument('--environment',choices=['flat','wind','obstacles'],default='flat');o.add_argument('--disabled-motor')
    r.add_argument('--settle',type=float,default=1.)
    r.add_argument('--slew',type=float,help='Override target slew in rad/s; defaults to gait declaration, or 1 for legacy gaits')
    r.add_argument('--initial-sole-clearance',type=float,help='Initial mesh-to-ground clearance in meters; translates only the starting free base')
    r.add_argument('--friction-scenario',choices=['model','equal_contact','rear_sliding','rear_low_drag'],default='model',help='Explicit assumed contact scenario; model retains MJCF defaults')
    a=p.parse_args()
    if a.command=='model':print(write_models(a.out,json.loads(Path(a.spec).read_text()) if a.spec else None))
    elif a.command=='run':
        gait=json.loads(Path(a.gait).read_text()) if a.gait else make_gait(pattern=a.pattern)
        friction=None
        if a.friction_scenario!='model':
            from .paddle import FRICTION_SCENARIOS
            profile=json.loads((Path(a.model).parent/'profile.json').read_text())
            scenario=FRICTION_SCENARIOS[a.friction_scenario]
            friction={name:scenario['front' if leg.startswith('f') else 'rear'] for leg,name in profile['foot_geoms'].items()}
        slew=a.slew if a.slew is not None else gait.get('metadata',{}).get('target_slew_rad_s',1.)
        print(json.dumps(run_trial(gait,a.model,a.duration,settle=a.settle,record_dir=a.out,environment=a.environment,disabled_motor=a.disabled_motor,use_ik=a.ik,video=a.video,pad_friction=friction,paddle_slew_rad_s=slew,initial_sole_clearance_m=a.initial_sole_clearance),indent=2))
    else:print(json.dumps(run_study(a.out,a.iterations,a.seeds,model_path=a.model,duration=a.duration,energy_weight=a.energy_weight,impact_weight=a.impact_weight,environment=a.environment,disabled_motor=a.disabled_motor),indent=2))

if __name__=='__main__':main()

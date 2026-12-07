import argparse
import json
from pathlib import Path
from .model import write_models
from .gaits import make_gait
from .runner import run_trial
from .optimize import run_study

def main():
    p=argparse.ArgumentParser(description='ME193 provisional MuJoCo model and gait laboratory')
    sub=p.add_subparsers(dest='command',required=True)
    m=sub.add_parser('model');m.add_argument('--spec');m.add_argument('--out',default='models')
    r=sub.add_parser('run');r.add_argument('--gait');r.add_argument('--pattern',choices=['trot','pace','bound','walk'],default='trot');r.add_argument('--model',default='models/robot.xml');r.add_argument('--out',default='artifacts/baseline');r.add_argument('--duration',type=float,default=8);r.add_argument('--video',action='store_true');r.add_argument('--ik',action='store_true');r.add_argument('--environment',choices=['flat','wind','obstacles'],default='flat');r.add_argument('--disabled-motor')
    o=sub.add_parser('optimize');o.add_argument('--model',default='models/robot.xml');o.add_argument('--out',default='artifacts/optimization');o.add_argument('--iterations',type=int,default=30);o.add_argument('--seeds',type=int,nargs='+',default=[0,1,2]);o.add_argument('--duration',type=float,default=6);o.add_argument('--energy-weight',type=float,default=0);o.add_argument('--impact-weight',type=float,default=0);o.add_argument('--environment',choices=['flat','wind','obstacles'],default='flat');o.add_argument('--disabled-motor')
    a=p.parse_args()
    if a.command=='model':print(write_models(a.out,json.loads(Path(a.spec).read_text()) if a.spec else None))
    elif a.command=='run':
        gait=json.loads(Path(a.gait).read_text()) if a.gait else make_gait(pattern=a.pattern)
        print(json.dumps(run_trial(gait,a.model,a.duration,record_dir=a.out,environment=a.environment,disabled_motor=a.disabled_motor,use_ik=a.ik,video=a.video),indent=2))
    else:print(json.dumps(run_study(a.out,a.iterations,a.seeds,model_path=a.model,duration=a.duration,energy_weight=a.energy_weight,impact_weight=a.impact_weight,environment=a.environment,disabled_motor=a.disabled_motor),indent=2))

if __name__=='__main__':main()

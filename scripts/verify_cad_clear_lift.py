"""Long qualification of a frozen v4 CAD-constrained optimizer candidate."""
from pathlib import Path
import argparse,json,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.runner import run_trial
from scripts.run_lift_screen import qualifies
from scripts.run_quadruped_study import write

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--source',required=True);parser.add_argument('--name',required=True);parser.add_argument('--video',action='store_true');args=parser.parse_args()
 source=json.loads(Path(args.source).read_text(encoding='utf-8'));gait=source['gait'];out=Path('artifacts/cad_lift_search/cad_filtered_optimizer/verification');out.mkdir(exist_ok=True)
 if gait['model_id']!='me193-cad-clearance-v4':raise ValueError('Expected v4 model')
 checks={};dirs={}
 for duration in (30,60):
  folder=out/f'{args.name}_{duration}s';dirs[str(duration)]=str(folder)
  if(folder/'metrics.json').exists():
   old=json.loads((folder/'gait.json').read_text());assert old==gait,'Cached trial uses a different gait'
   metrics=json.loads((folder/'metrics.json').read_text())
  else:metrics=run_trial(gait,'models/cad_clearance/robot.xml',duration=duration,settle=5,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,record_dir=folder,video=args.video and duration==30)
  checks[str(duration)]=metrics;print(args.name,duration,metrics['speed_cm_s'],qualifies(metrics),metrics['minimum_joint_limit_margin_rad'],metrics['maximum_heading_error_deg'],flush=True)
 write(out/f'{args.name}.json',dict(source=source,source_path=args.source,metrics=checks,qualified=all(qualifies(m)for m in checks.values()),evidence_directories=dirs))

if __name__=='__main__':main()

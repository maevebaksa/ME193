"""Render a frozen v4 gait or source record without modifying selection."""
from pathlib import Path
import argparse,json,sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.runner import run_trial
from scripts.run_lift_screen import qualifies

def main():
 p=argparse.ArgumentParser();p.add_argument('--source',required=True);p.add_argument('--out',required=True);a=p.parse_args();r=json.loads(Path(a.source).read_text());g=r.get('gait',r)
 if g['model_id']!='me193-cad-clearance-v4':raise ValueError('Expected v4 gait')
 m=run_trial(g,'models/cad_clearance/robot.xml',duration=30,settle=5,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,record_dir=Path(a.out),video=True)
 if not qualifies(m):raise RuntimeError('Rendered replay failed qualification')
 print('Rendered',m['speed_cm_s'],flush=True)

if __name__=='__main__':main()

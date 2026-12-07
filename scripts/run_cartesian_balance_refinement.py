"""Matched local contact-height/traction refinement of a positive, curved candidate."""
import itertools
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.cartesian_paddle import make_cartesian_paddle
from me193.sim.runner import run_trial


def qualified(m):
    return (not m['fallen'] and min(m[k] for k in ('speed_m_s','phase_aligned_speed_m_s','phase_aligned_base_speed_m_s'))>0
        and abs(m['final_heading_change_deg'])<=15 and m['maximum_heading_error_deg']<=20
        and abs(m['lateral_displacement_m'])<=max(.02,.2*m['forward_displacement_m'])
        and m['minimum_joint_limit_margin_rad']>=.02)


def main():
    profile=json.loads(Path('models/cad/profile.json').read_text())
    source=Path('artifacts/cad_cartesian_straight/optimization/hillclimb_2.json')
    best=json.loads(source.read_text())['best'];initial=best['gait']['trajectory']['frames'][0]['positions']
    rear={n:initial[n] for n in ('rl_hip','rl_knee','rr_hip','rr_knee')}
    friction={name:[.8 if leg.startswith('f') else .1,.005,.0001] for leg,name in profile['foot_geoms'].items()}
    out=Path('artifacts/cad_cartesian_balance_refinement');out.mkdir(exist_ok=True)
    rows=[]
    for index,(height,scale) in enumerate(itertools.product((.004,.007,.01,.013),(.95,1.15,1.35,1.55))):
        destination=out/f'case_{index:02d}';record=destination/'record.json';destination.mkdir(exist_ok=True)
        if record.exists():row=json.loads(record.read_text())
        else:
            parameters={**best['parameters'],'right_height_offset_m':height,'right_stroke_scale':scale}
            try:
                gait=make_cartesian_paddle(profile,**parameters,front_hip_rad=.03,front_knee_rad=.735,rear_pose=rear)
                m=run_trial(gait,'models/cad/robot.xml',duration=30,settle=3,pad_friction=friction)
                row=dict(parameters=parameters,gait=gait,metrics=m,qualified=qualified(m))
            except ValueError as exc:row=dict(parameters=parameters,error=str(exc),qualified=False)
            record.write_text(json.dumps(row,indent=2)+'\n')
        rows.append(row);m=row.get('metrics',{})
        print(index,'base',m.get('phase_aligned_base_speed_m_s'),'yaw',m.get('final_heading_change_deg'),'margin',m.get('minimum_joint_limit_margin_rad'),'qualified',row['qualified'],flush=True)
    eligible=sorted((r for r in rows if r['qualified']),key=lambda r:r['metrics']['phase_aligned_base_speed_m_s'],reverse=True)
    verification=[]
    for rank,row in enumerate(eligible[:3],1):
        m=run_trial(row['gait'],'models/cad/robot.xml',duration=60,settle=5,pad_friction=friction,record_dir=out/f'final_{rank}')
        verification.append(dict(candidate=row,metrics=m,qualified=qualified(m)))
    (out/'summary.json').write_text(json.dumps(dict(source=str(source),pad_friction=friction,trials=rows,verification=verification,hardware_validated=False),indent=2)+'\n')


if __name__=='__main__':main()

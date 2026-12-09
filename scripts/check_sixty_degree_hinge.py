"""Matched eight-cycle study of 60-degree TOTAL fixed hinge travel."""
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
from scripts.foot_design_sim import run_trial
from scripts.optimize_foot_catch import write,assessment
from me193.robot.standing import standing_pose


def main():
    out=ROOT/'artifacts/foot_design_research/sixty_degree_v1'
    if (out/'manifest.json').exists():raise ValueError('Existing study preserved')
    gait=json.loads((ROOT/'gaits/forward120/recovered-crawl.json').read_text())
    old=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    refs={'original_study_center':{n:s['offset_rad'] for n,s in old['joints'].items()},
          'recovered_gait_center':{n:s['offset_rad'] for n,s in gait['joints'].items()},
          'stand_center':standing_pose(config)}
    duration=3+8/(gait['frequency_hz']*.25)
    write(out/'manifest.json',dict(total_travel_deg=60,offsets_deg=[-30,30],references=refs,
        duration_s=duration,cycles=8,scale=.25,mu_high=1.8,mu_low=.25,
        limitations='Ideal soft joint constraints; no actual stop geometry, latch or stop structural-load validation. Friction and motor model unmeasured.'))
    records=[]
    for reference in ('unrestricted',*refs):
        for pad in ('full','trimmed'):
            name=reference+'/'+pad;variant={} if reference=='unrestricted' else dict(id='total60',hinge_offsets_deg=[-30,30])
            print(name,'start',flush=True)
            try:
                m=run_trial(gait,foot_variant=variant,reference_hardware_pose=refs.get(reference,refs['original_study_center']),
                    duration=duration,pad_mode=pad,mu_high=1.8,record_dir=out/name)
                r=dict(case=name,metrics=m,**assessment([m]))
                r['near_stop_foot_seconds']=sum(f['near_stop_time_s'] for f in m['feet'].values())
                r['minimum_stop_margin_deg']=min(f['minimum_stop_margin_deg'] for f in m['feet'].values())
            except ValueError as error:r=dict(case=name,qualified=False,incompatible=str(error))
            records.append(r);write(out/'progress.json',records)
            print(name,'qualified',r['qualified'],'incompatible',r.get('incompatible'),flush=True)
    write(out/'complete.json',dict(records=records,note='Simulation only. Stop pressure/penetration must be reviewed in addition to gait gates.'))
    for r in records:
        m=r.get('metrics',{})
        print(r['case'],{k:m.get(k) for k in ('speed_m_s','loaded_tilt_peak_deg','body_tilt_peak_deg','torque_utilization_peak')},'stop_s',r.get('near_stop_foot_seconds'),flush=True)


if __name__=='__main__':main()

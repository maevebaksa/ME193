import json
from pathlib import Path
from scripts.optimize_hard_stop import planned_clearance,assess_hard
from me193.robot.standing import standing_pose

ROOT=Path(__file__).resolve().parents[1]


def test_original_gait_rear_motion_conflicts_with_new_stop():
    gait=json.loads((ROOT/'gaits/forward120/recovered-crawl.json').read_text())
    profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    assert -3.7<planned_clearance(gait,profile,standing_pose(config))<-3.5


def test_simulation_qualification_rejects_soft_stop_overtravel():
    m=dict(fallen=False,body_tilt_peak_deg=5.,loaded_tilt_peak_deg=10.,tracking_peak_deg=2.,
           torque_utilization_peak=.5,speed_m_s=.003,drift_m=.001,duration_s=30.,
           loaded_tilt_time_s={'30':0.,'60':0.,'80':0.},hard_stop={'max_overtravel_deg':0.})
    assert assess_hard(m)['qualified']
    m['hard_stop']['max_overtravel_deg']=.11
    assert not assess_hard(m)['qualified']

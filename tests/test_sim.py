import math
import xml.etree.ElementTree as ET
import pytest
from me193.sim.model import fk,ik,write_models,JOINTS
from me193.sim.gaits import make_gait,sample,ik_targets

def test_inverse_kinematics_roundtrip():
    for hip in (-.6,-.2,.3):
        for knee in (.2,.8,1.5):
            x,z=fk(hip,knee)
            assert ik(x,z)==pytest.approx((hip,knee),abs=1e-9)
    with pytest.raises(ValueError):ik(1,1)

def test_gait_joint_limits_and_periodicity():
    for pattern in ('trot','pace','bound','walk'):
        g=make_gait(pattern=pattern)
        assert sample(g,0)==pytest.approx(sample(g,1/g['frequency_hz']))
        for i in range(100):
            angles=sample(g,i/100)
            assert set(angles)==set(JOINTS)
            for name,value in angles.items():
                lower,upper=(-1.2,1.2) if name.endswith('hip') else ((-.1,2.2) if name.endswith('knee') else (-.7,.7))
                assert lower<=value<=upper

def test_model_has_complete_urdf_and_named_actuators(tmp_path):
    write_models(tmp_path)
    urdf=ET.parse(tmp_path/'robot.urdf').getroot()
    assert len(urdf.findall("joint[@type='revolute']"))==10
    for link in urdf.findall('link'):
        assert link.find('inertial/mass') is not None
        assert link.find('inertial/inertia') is not None
        assert link.find('collision/geometry') is not None
    for joint in urdf.findall("joint[@type='revolute']"):
        assert float(joint.find('limit').get('upper'))>float(joint.find('limit').get('lower'))
    xml=ET.parse(tmp_path/'robot.xml').getroot()
    assert {x.get('name') for x in xml.findall('actuator/position')}==set(JOINTS)

def test_mujoco_physics_trial(tmp_path):
    pytest.importorskip('mujoco')
    from me193.sim.runner import run_trial
    model=write_models(tmp_path)
    result=run_trial(make_gait(),model,duration=1.3,settle=.5)
    assert math.isfinite(result['speed_m_s'])
    assert result['speed_cm_s']==pytest.approx(result['speed_m_s']*100)
    assert result['measured_interval_s']>0
    assert result['simulator']=='MuJoCo'

def test_ik_foot_path_is_reachable():
    for i in range(100):
        angles=ik_targets(i/100)
        assert all(math.isfinite(v) for v in angles.values())

def test_best_speed_is_independent_of_penalized_score(monkeypatch):
    import me193.sim.optimize as search
    speeds=iter([.2,.4,.1]);energies=iter([1.,100.,.1])
    def trial(*args,**kwargs):
        return dict(speed_m_s=next(speeds),absolute_mechanical_work_J=next(energies),
                    peak_joint_constraint_norm_Nm=0.,fallen=False,lateral_displacement_m=0.)
    monkeypatch.setattr(search,'run_trial',trial)
    result=search.optimize(iterations=3,energy_weight=.1)
    assert [h['best_speed_m_s'] for h in result['history']]==[.2,.4,.4]
    assert result['best']['metrics']['speed_m_s']==.2


def test_infeasible_search_candidates_are_recorded_without_invented_measurements():
    import json
    from me193.sim.optimize import optimize
    def impossible(parameters):raise ValueError('Foot target exceeds knee travel')
    result=optimize(iterations=3,gait_factory=impossible,invalid_candidates='record')
    assert result['best'] is None
    assert len(result['history'])==3
    for row in result['history']:
        assert row['invalid'] and row['speed_m_s'] is None and row['fallen'] is None
        assert row['error']=='Foot target exceeds knee travel' and row['parameters']
    json.dumps(result,allow_nan=False)


def test_configured_recommended_gait_selected_without_arming():
    import json
    from pathlib import Path
    from me193.robot.runtime import RobotRuntime
    from me193.sim.paddle import make_paddle_gait
    profile=json.loads(Path('models/cad/profile.json').read_text())
    config=json.loads(Path('configs/robot-cad.json').read_text())
    gaits=[make_paddle_gait(profile,mode=mode) for mode in ('alternating','synchronized')]
    config['default_gait']=gaits[1]['id']
    runtime=RobotRuntime(config,gaits)
    assert runtime.gait_id==gaits[1]['id'] and not runtime.armed

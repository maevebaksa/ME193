import copy
import json
import math
from pathlib import Path
from unittest.mock import Mock
import pytest
from me193.robot.runtime import RobotRuntime
from me193.robot.hardware import LX16Hardware

@pytest.fixture
def robot(tmp_path):
    c=json.loads((Path(__file__).resolve().parents[1]/'configs/robot-forward120.json').read_text())
    p=tmp_path/'robot.json';p.write_text(json.dumps(c))
    r=RobotRuntime(c,[],config_path=p)
    r.dispatch('arm',{});r.dispatch('servo_calibration_release',{})
    r.hardware.move=Mock();r.hardware.arm=Mock()
    return r,p

def expected(r):return {n:j['zero_deg'] for n,j in r.config['joints'].items()}

def test_capture_all_reads_ten_actual_angles_and_saves_once_without_torque(robot,monkeypatch):
    r,p=robot;old=expected(r)
    angles={n:119+i*.24 for i,n in enumerate(r.config['joints'])}
    for n,v in angles.items():r.hardware.bus[r.config['joints'][n]['id']]=v
    save=Mock(wraps=r.save_config);monkeypatch.setattr(r,'save_config',save)
    r.dispatch('servo_calibration_capture_all',{'expected_zero_deg':old})
    assert expected(r)==angles and not r.armed and not r.hardware.armed
    assert all(v==0 for v in r.hardware.positions.values())
    assert r.telemetry()['calibration']['saved_all']
    assert json.loads(p.read_text())==r.config
    save.assert_called_once();r.hardware.move.assert_not_called();r.hardware.arm.assert_not_called()

@pytest.mark.parametrize('failure',['last_read','disk','stale','armed'])
def test_all_or_nothing_capture(robot,monkeypatch,failure):
    r,p=robot;old=expected(r);before=copy.deepcopy(r.config);raw=p.read_bytes();positions=dict(r.hardware.positions)
    if failure=='last_read':
        read=r.hardware.read_physical_angle;last=list(r.config['joints'])[-1]
        def faulty(n):
            if n==last:raise TimeoutError()
            return read(n)
        monkeypatch.setattr(r.hardware,'read_physical_angle',faulty)
    elif failure=='disk':monkeypatch.setattr(r,'save_config',Mock(side_effect=OSError()))
    elif failure=='stale':old['arm_r']+=1
    else:r.armed=True
    with pytest.raises(ValueError):r.dispatch('servo_calibration_capture_all',{'expected_zero_deg':old})
    assert r.config==before and p.read_bytes()==raw and r.hardware.positions==positions
    r.hardware.move.assert_not_called();r.hardware.arm.assert_not_called()

def test_release_and_capture_without_torque_poll(robot,monkeypatch):
    r,_=robot;r.armed=True;r.manual['forward']=1
    poll=Mock(side_effect=TimeoutError());monkeypatch.setattr(r.hardware,'torque_enabled',poll)
    r.dispatch('servo_calibration_release',{})
    r.dispatch('servo_calibration_capture_all',{'expected_zero_deg':expected(r)})
    poll.assert_not_called()
    assert not r.armed and not any(r.manual.values())
    assert r.telemetry()['calibration']['released']

def test_real_torque_read_is_fresh():
    h=LX16Hardware.__new__(LX16Hardware);h.servos={'arm_r':Mock()}
    h.torque_enabled('arm_r')
    h.servos['arm_r'].is_torque_enabled.assert_called_once_with(poll_hardware=True)


def test_reset_all_eight_leg_offsets_preserves_arm_trims_and_travel(robot,monkeypatch):
    r,p=robot
    r.config['foot_lift_mm']=dict(fl=1.5,fr=-2,rl=0,rr=2)
    centers={name:118+i*.72 for i,name in enumerate(r.config['joints'])}
    r.persist_servo_centers(centers,expected(r))
    before=copy.deepcopy(r.config)
    save=Mock(wraps=r.save_config);monkeypatch.setattr(r,'save_config',save)
    legs={name:v for name,v in centers.items() if not name.startswith('arm_')}
    r.dispatch('servo_calibration_reset_legs',{'expected_zero_deg':legs})
    assert not r.armed and not r.telemetry()['calibration']['released']
    assert len(legs)==8 and json.loads(p.read_text())==r.config
    for name in legs:
        joint=r.config['joints'][name]
        assert joint['zero_deg']==120
        for key in ('id','direction'):
            assert joint[key]==before['joints'][name][key]
        for key in ('min_rad','max_rad'):
            assert 120+joint['direction']*math.degrees(joint[key])==pytest.approx(
                centers[name]+joint['direction']*math.degrees(before['joints'][name][key]))
    for name in ('arm_l','arm_r'):
        assert r.config['joints'][name]==before['joints'][name]
    assert r.config['foot_lift_mm']==before['foot_lift_mm']
    save.assert_called_once();r.hardware.move.assert_not_called();r.hardware.arm.assert_not_called()


@pytest.mark.parametrize('failure',['armed','setup','stale','missing','extra_arm','disk'])
def test_reset_legs_rejects_invalid_requests_without_partial_changes(robot,monkeypatch,failure):
    r,p=robot
    r.persist_servo_center('fl_hip',124,120)
    before=copy.deepcopy(r.config);raw=p.read_bytes();positions=dict(r.hardware.positions)
    legs={name:v for name,v in expected(r).items() if not name.startswith('arm_')}
    if failure=='armed':r.armed=True
    elif failure=='setup':r.setup=True
    elif failure=='stale':legs['rr_knee']+=1
    elif failure=='missing':del legs['fl_knee']
    elif failure=='extra_arm':legs['arm_l']=120
    else:monkeypatch.setattr(r,'save_config',Mock(side_effect=OSError()))
    with pytest.raises(ValueError):r.dispatch('servo_calibration_reset_legs',{'expected_zero_deg':legs})
    assert r.config==before and p.read_bytes()==raw and r.hardware.positions==positions
    r.hardware.move.assert_not_called();r.hardware.arm.assert_not_called()


def test_move_all_to_absolute_120_preserves_calibration_and_invalidates_stand(robot):
    r,p=robot
    centers={name:116+i*.72 for i,name in enumerate(r.config['joints'])}
    r.persist_servo_centers(centers,expected(r))
    before=p.read_bytes()
    r.dispatch('arm',{})
    r.inverted_ready=True
    r.dispatch('servo_calibration_move',dict(joints=list(centers),raw_deg=120))
    r.hardware.move.assert_called_once()
    targets=r.hardware.move.call_args.args[0]
    assert len(targets)==10 and r.hardware.move.call_args.kwargs=={'duration_ms':3000}
    for name,joint in r.config['joints'].items():
        assert joint['zero_deg']+joint['direction']*math.degrees(targets[name])==pytest.approx(120)
    assert r.telemetry()['calibration']['busy'] and not r.inverted_ready
    assert expected(r)==centers and p.read_bytes()==before

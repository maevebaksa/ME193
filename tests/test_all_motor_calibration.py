import copy
import json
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

@pytest.mark.parametrize('failure',['last_read','disk','stale','torque','armed'])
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
    elif failure=='torque':monkeypatch.setattr(r.hardware,'torque_enabled',lambda n:n=='arm_r')
    else:r.armed=True
    with pytest.raises(ValueError):r.dispatch('servo_calibration_capture_all',{'expected_zero_deg':old})
    assert r.config==before and p.read_bytes()==raw and r.hardware.positions==positions
    r.hardware.move.assert_not_called();r.hardware.arm.assert_not_called()

def test_release_verifies_all_ten_and_disarms(robot,monkeypatch):
    r,_=robot;r.armed=True;r.manual['forward']=1
    poll=Mock(return_value=False);monkeypatch.setattr(r.hardware,'torque_enabled',poll)
    r.dispatch('servo_calibration_release',{})
    assert poll.call_count==10 and not r.armed and not any(r.manual.values())
    assert r.telemetry()['calibration']['released']

def test_real_torque_read_is_fresh():
    h=LX16Hardware.__new__(LX16Hardware);h.servos={'arm_r':Mock()}
    h.torque_enabled('arm_r')
    h.servos['arm_r'].is_torque_enabled.assert_called_once_with(poll_hardware=True)

"""Straight-position capture reads actual motor position and never commands it."""
import copy
import json
import math
from unittest.mock import Mock

import pytest

from me193.robot.hardware import LX16Hardware, validate_config
from me193.robot.runtime import RobotRuntime


@pytest.fixture
def robot(tmp_path):
    config = {'model_id':'test', 'gpio':{'pump':14,'valve':15}, 'joints':{
        name:dict(id=i,zero_deg=120.,direction=direction,min_rad=-2*math.pi/3,max_rad=2*math.pi/3)
        for name,i,direction in [('fl_hip',11,-1),('fl_knee',12,1)]}}
    path = tmp_path/'robot.json';path.write_text(json.dumps(config))
    clock = [10.]
    runtime = RobotRuntime(config,[],config_path=path,clock=lambda:clock[0])
    runtime.dispatch('arm',{})
    return runtime,path,clock


@pytest.mark.parametrize('joint',['fl_hip','fl_knee'])
def test_capture_measured_not_target_preserves_full_physical_range(robot,joint):
    r,path,_=robot
    r.hardware.positions[joint]=.4
    r.hardware.bus[r.config['joints'][joint]['id']]=122.
    r.hardware.move=Mock();r.hardware.stop=Mock()
    r.dispatch('servo_calibration_capture',dict(joint=joint,expected_zero_deg=120.))
    assert r.armed and r.hardware.positions[joint]==0
    r.hardware.move.assert_not_called();r.hardware.stop.assert_not_called()
    spec=r.config['joints'][joint]
    assert spec['zero_deg']==122 and json.loads(path.read_text())['joints'][joint]==spec
    assert sorted(spec['zero_deg']+spec['direction']*math.degrees(spec[k]) for k in ('min_rad','max_rad'))==pytest.approx([0,240])
    validate_config(r.config)
    assert r.telemetry()['calibration']['raw_deg']==122


def test_lx_read_calls_actual_hardware_method():
    backend=LX16Hardware.__new__(LX16Hardware)
    backend.servos={'fl_hip':Mock()};backend.servos['fl_hip'].get_physical_angle.return_value=123.
    backend.positions={'fl_hip':-.2}
    assert backend.read_physical_angle('fl_hip')==123.
    backend.servos['fl_hip'].get_physical_angle.assert_called_once_with()


def test_read_allowed_disarmed_and_does_not_move(robot):
    r,_,_=robot;r.dispatch('disarm',{})
    r.hardware.bus[11]=123;r.hardware.move=Mock()
    r.dispatch('servo_calibration_read',{'joint':'fl_hip'})
    assert r.telemetry()['calibration']['raw_deg']==123 and not r.armed
    r.hardware.move.assert_not_called()


@pytest.mark.parametrize('bad',['timeout','nan','outside','stale','disk','gait'])
def test_capture_failure_atomic_no_disarm(robot,monkeypatch,bad):
    r,path,_=robot;r.owner='deck'
    if bad=='timeout':r.hardware.read_physical_angle=Mock(side_effect=TimeoutError())
    elif bad=='nan':r.hardware.bus[11]=float('nan')
    elif bad=='outside':r.hardware.bus[11]=241.
    elif bad=='disk':monkeypatch.setattr(r,'save_config',Mock(side_effect=OSError('disk full')))
    elif bad=='gait':
        r.hardware.bus[11]=1.
        r.gaits['g']=dict(joints={'fl_hip':dict(offset_rad=1.,amplitude_rad=.5)})
        r.gaits['g']['id']='g'
    before=copy.deepcopy(r.config);positions=dict(r.hardware.positions);original=path.read_bytes()
    r.hardware.move=Mock();r.hardware.stop=Mock()
    reply=r.receive(dict(version=1,id='capture',seq=1,type='servo_calibration_capture',token='',
                         payload=dict(joint='fl_hip',expected_zero_deg=119 if bad=='stale' else 120)),('deck',1))
    assert not reply['ok'] and r.armed
    assert r.config==before and r.hardware.positions==positions and path.read_bytes()==original
    r.hardware.move.assert_not_called();r.hardware.stop.assert_not_called()


def test_jog_uses_fresh_read_not_target_and_blocks_other_motion_until_done(robot):
    r,_,clock=robot;r.hardware.positions['fl_hip']=.5;r.hardware.bus[11]=125.
    r.dispatch('servo_calibration_move',dict(joints=['fl_hip'],delta_deg=1))
    assert r.hardware.bus[11]==pytest.approx(126.)
    assert r.telemetry()['calibration']['busy'] and r.telemetry()['calibration']['raw_deg'] is None
    for command,payload in [('servo_calibration_capture',dict(joint='fl_hip',expected_zero_deg=120)),
                            ('servo_calibration_move',dict(joints=['fl_hip'],delta_deg=1)),
                            ('manual',dict(forward=1)),('home',{}),('servo',dict(joint='fl_hip',position_rad=0))]:
        with pytest.raises(ValueError,match='finish'):r.dispatch(command,payload)
    r.dispatch('manual',{})
    clock[0]+=1.1
    r.dispatch('servo_calibration_capture',dict(joint='fl_hip',expected_zero_deg=120))
    assert r.config['joints']['fl_hip']['zero_deg']==pytest.approx(126.)


@pytest.mark.parametrize('state',['disarmed','stand','manual','script','queue'])
def test_moves_and_capture_require_stationary_explicit_arm(robot,state):
    r,_,_=robot
    if state=='disarmed':r.dispatch('disarm',{})
    elif state=='stand':r.stand_in_progress=True
    elif state=='manual':r.manual['forward']=.1
    elif state=='script':r.step_command='wait'
    else:r.steps=[{'command':'forward','cycles':1}]
    r.hardware.move=Mock()
    for kind,payload in [('servo_calibration_move',dict(joints=['fl_hip'],raw_deg=120)),
                         ('servo_calibration_capture',dict(joint='fl_hip',expected_zero_deg=120))]:
        with pytest.raises(ValueError):r.dispatch(kind,payload)
    r.hardware.move.assert_not_called()


def test_all_120_validates_entire_selection_before_move_and_uses_slow_duration(robot):
    r,_,_=robot;r.hardware.move=Mock()
    with pytest.raises(ValueError):r.dispatch('servo_calibration_move',dict(joints=['fl_hip','missing'],raw_deg=120))
    r.hardware.move.assert_not_called()
    r.dispatch('servo_calibration_move',dict(joints=['fl_hip','fl_knee'],raw_deg=120))
    r.hardware.move.assert_called_once_with({'fl_hip':0.,'fl_knee':0.},duration_ms=3000)


def test_legacy_center_rebases_limits_without_moving(robot):
    r,_,_=robot;r.dispatch('disarm',{});r.hardware.positions['fl_hip']=.3
    old_raw=120-math.degrees(.3);r.hardware.move=Mock()
    r.dispatch('servo_center',dict(joint='fl_hip',expected_zero_deg=120,zero_deg=122))
    assert 122-math.degrees(r.hardware.positions['fl_hip'])==pytest.approx(old_raw)
    validate_config(r.config);r.hardware.move.assert_not_called()


@pytest.mark.parametrize('center',[0.,.24,119.76,121.23456,239.76,240.])
@pytest.mark.parametrize('joint',['fl_hip','fl_knee'])
def test_rebased_physical_endpoints_pass_strict_hardware_limits(robot,center,joint):
    r,_,_=robot;r.hardware.bus[r.config['joints'][joint]['id']]=center
    r.dispatch('servo_calibration_capture',dict(joint=joint,expected_zero_deg=120))
    spec=r.config['joints'][joint]
    for field in ('min_rad','max_rad'):
        raw=spec['zero_deg']+spec['direction']*math.degrees(spec[field])
        assert 0<=raw<=240
        r.hardware.move({joint:spec[field]})
    assert sorted(spec['zero_deg']+spec['direction']*math.degrees(spec[field]) for field in ('min_rad','max_rad'))==pytest.approx([0,240],abs=1e-10)

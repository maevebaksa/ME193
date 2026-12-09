"""Selecting a gait is inert; explicit setup applies its complete pose."""
import copy
import json
from pathlib import Path

import pytest

from me193.robot.runtime import RobotRuntime
from me193.shared import sample_gait

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture
def robot():
    config=json.loads((ROOT/'configs/robot-cad-bracket.json').read_text())
    baseline=json.loads((ROOT/'gaits/cad-bracket/four-leg-fast.json').read_text())
    tucked=copy.deepcopy(baseline);tucked['id']='test-tucked'
    for name in ('arm_l','arm_r'):
        tucked['joints'][name]['offset_rad']=-.6
        for frame in tucked['trajectory']['frames']:frame['positions'][name]=-.6
    config['scripts']['home']=[{'command':'pose','use_selected_gait':True,'duration_s':3}]
    config['scripts']['startup']=copy.deepcopy(config['scripts']['home'])
    clock=[0.];runtime=RobotRuntime(config,[baseline,tucked],clock=lambda:clock[0])
    return runtime,clock,baseline,tucked


def test_selected_startup_includes_arms_and_legs_with_explicit_duration(robot,monkeypatch):
    runtime,clock,baseline,tucked=robot;before=dict(runtime.hardware.positions)
    calls=[];original=runtime.hardware.move
    def capture(positions,duration_ms=50):
        calls.append((dict(positions),duration_ms));original(positions,duration_ms)
    monkeypatch.setattr(runtime.hardware,'move',capture)
    runtime.dispatch('gait_select',{'id':tucked['id']})
    assert runtime.hardware.positions==before and not calls
    runtime.dispatch('arm',{})
    runtime.dispatch('startup',{})
    assert not calls
    clock[0]=.02;runtime.tick()
    assert calls==[(sample_gait(tucked,0.),3000)]
    assert len(calls[0][0])==10 and runtime.step_remaining==3
    # Changing selection alone must not revert the commanded arm pose.
    runtime.dispatch('disarm',{});runtime.dispatch('gait_select',{'id':baseline['id']})
    assert runtime.hardware.positions['arm_l']==-.6


def test_manual_arm_remains_independent_during_tucked_gait_motion(robot):
    runtime,clock,_,tucked=robot
    runtime.dispatch('gait_select',{'id':tucked['id']});runtime.dispatch('arm',{});runtime.dispatch('startup',{})
    clock[0]=.02;runtime.tick()
    runtime.dispatch('manual',{'forward':1,'arm_x':1,'arm_y':-1})
    clock[0]+=.02;runtime.tick()
    assert runtime.hardware.positions['arm_l']==pytest.approx(-.59)
    assert runtime.hardware.positions['arm_r']==pytest.approx(-.61)
    runtime.dispatch('manual',{'forward':1})
    clock[0]+=.02;runtime.tick()
    assert runtime.hardware.positions['arm_l']==pytest.approx(-.59)
    assert runtime.hardware.positions['arm_r']==pytest.approx(-.61)


def test_home_ignores_selected_gait_and_old_script_preserves_servo_calibration(robot,monkeypatch):
    runtime,clock,_,tucked=robot
    runtime.config['joints']['arm_l']['zero_deg']=117
    runtime.config['joints']['arm_l']['direction']=-1
    before=copy.deepcopy(runtime.config['joints'])
    calls=[]
    monkeypatch.setattr(runtime.hardware,'move',lambda positions,duration_ms=50:calls.append((dict(positions),duration_ms)))
    runtime.dispatch('gait_select',{'id':tucked['id']});runtime.dispatch('arm',{})
    runtime.dispatch('home',{});clock[0]=.02;runtime.tick()
    assert calls==[({name:0. for name in before},3000)]
    assert runtime.config['joints']==before


@pytest.mark.parametrize('selected',[False,True])
def test_selected_setup_restarts_gait_phase_but_legacy_pose_preserves_it(robot,selected):
    runtime,clock,_,tucked=robot
    runtime.dispatch('gait_select',{'id':tucked['id']});runtime.dispatch('arm',{})
    runtime.phase_time=1.234
    step={'command':'pose','use_selected_gait':selected,'positions':{'arm_l':.1},'duration_s':3}
    runtime.dispatch('script',{'steps':[step]})
    assert runtime.phase_time==1.234  # Validation must not change motion state.
    clock[0]=.02;runtime.tick()
    assert runtime.phase_time==pytest.approx(0 if selected else 1.234)
    runtime.dispatch('manual',{'forward':1});clock[0]+=.02;runtime.tick()
    assert runtime.phase_time==pytest.approx(.02 if selected else 1.254)


@pytest.mark.parametrize('marker',[None,0,1,'true',[],{}])
def test_selected_marker_requires_boolean(robot,marker):
    runtime,*_=robot
    with pytest.raises(ValueError,match='boolean'):
        runtime.validate_steps([{'command':'pose','use_selected_gait':marker,'positions':{}}])


def test_selected_marker_requires_available_gait(robot):
    runtime,*_=robot;runtime.gait_id='missing'
    with pytest.raises(ValueError,match='Select a gait'):
        runtime.validate_steps([{'command':'pose','use_selected_gait':True}])


@pytest.mark.parametrize('marker',[{}, {'use_selected_gait':False}])
def test_legacy_explicit_pose_is_unchanged(robot,marker):
    runtime,*_=robot
    step={'command':'pose','positions':{'arm_l':.2},'duration_s':1.5,**marker}
    result=runtime.validate_steps([step])[0]
    assert result['positions']=={'arm_l':.2} and result['duration_s']==1.5
    assert step['positions']=={'arm_l':.2}

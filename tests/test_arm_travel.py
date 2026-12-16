import json
import math
from pathlib import Path

import pytest

from me193.robot.runtime import RobotRuntime


@pytest.fixture
def robot(tmp_path):
    config=json.loads((Path(__file__).parents[1]/'configs/robot-forward120.json').read_text())
    return RobotRuntime(config,[],clock=lambda:1.,config_path=tmp_path/'robot.json')


def test_arm_both_directions_and_tighter_calibration(robot):
    assert robot.telemetry()['arm_limit_deg']==90
    robot.config['joints']['arm_r']['min_rad']=-1.
    robot.dispatch('arm',{})
    for sign in (1,-1):
        robot.dispatch('manual',dict(arm_x=sign,arm_y=-sign))
        for _ in range(100):
            robot.last_tick=.9
            robot.tick()
        assert robot.hardware.positions['arm_l']==sign*math.pi/2
        assert robot.hardware.positions['arm_r']==(-1. if sign==1 else math.pi/2)
        assert robot.hardware.bus[51]==120+90*sign
    assert all(v==0 for k,v in robot.hardware.positions.items() if not k.startswith('arm'))


def test_persist_and_reject_bypasses(robot):
    before=robot.hardware.positions.copy()
    for value in (0,91,True,75.5,'80'):
        with pytest.raises(ValueError):
            robot.dispatch('arm_limit_deg',dict(degrees=value))
    robot.dispatch('arm_limit_deg',dict(degrees=70))
    assert robot.hardware.positions==before
    assert RobotRuntime(json.loads(robot.config_path.read_text()),[]).telemetry()['arm_limit_deg']==70
    robot.dispatch('arm',{})
    for kind,payload in [('arm_limit_deg',dict(degrees=80)),
                         ('servo',dict(joint='arm_l',position_rad=1.4)),
                         ('servo_calibration_move',dict(joints=['arm_r'],raw_deg=200)),
                         ('script',dict(steps=[dict(command='pose',positions={'arm_r':-1.3})]))]:
        with pytest.raises(ValueError):
            robot.dispatch(kind,payload)
    with pytest.raises(ValueError):
        robot.hardware.move({'fl_hip':.1,'arm_l':1.4})
    assert robot.hardware.positions==before


def test_displaced_joint_does_not_snap_to_endpoint(robot):
    robot.dispatch('arm',{})
    robot.hardware.positions['arm_l']=1.9
    robot.dispatch('manual',dict(arm_x=-1,arm_y=1))
    robot.last_tick=.9
    robot.tick()
    assert robot.hardware.positions['arm_l']==1.9
    assert robot.hardware.positions['arm_r']>0

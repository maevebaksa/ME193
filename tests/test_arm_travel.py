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
    assert robot.telemetry()['arm_limits_deg']==dict(arm_l=[-90,70],arm_r=[-90,90])
    robot.config['joints']['arm_r']['min_rad']=-1.
    robot.dispatch('arm',{})
    for sign in (1,-1):
        robot.dispatch('manual',dict(arm_x=sign,arm_y=-sign))
        for _ in range(100):
            robot.last_tick=.9
            robot.tick()
        assert robot.hardware.positions['arm_l']==math.radians(70 if sign==1 else -90)
        assert robot.hardware.positions['arm_r']==(-1. if sign==1 else math.pi/2)
        assert robot.hardware.bus[51]==(190 if sign==1 else 30)
    assert all(v==0 for k,v in robot.hardware.positions.items() if not k.startswith('arm'))


def test_persist_and_reject_bypasses(robot):
    before=robot.hardware.positions.copy()
    limits=dict(arm_l=[-65,55],arm_r=[-70,60])
    for value in ([1,50],[-91,50],[-30,91],[-50,-1],[True,55],[-50,70.5],None):
        with pytest.raises(ValueError):
            robot.dispatch('arm_limits_deg',dict(limits,arm_l=value))
    robot.dispatch('arm_limits_deg',limits)
    assert robot.hardware.positions==before
    assert RobotRuntime(json.loads(robot.config_path.read_text()),[]).telemetry()['arm_limits_deg']==limits
    robot.dispatch('arm',{})
    for kind,payload in [('arm_limits_deg',limits),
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


def test_migrate_old_limit_and_check_all_edges(robot):
    robot.config['arm_limit_deg']=80
    assert robot.telemetry()['arm_limits_deg']==dict(arm_l=[-80,70],arm_r=[-80,80])
    limits=dict(arm_l=[-62,54],arm_r=[-45,81])
    robot.dispatch('arm_limits_deg',limits)
    assert 'arm_limit_deg' not in json.loads(robot.config_path.read_text())
    robot.dispatch('arm',{})
    for name,(low,high) in limits.items():
        for endpoint,step in [(low,-1),(high,1)]:
            robot.hardware.move({name:math.radians(endpoint)})
            with pytest.raises(ValueError):
                robot.hardware.move({name:math.radians(endpoint+step)})

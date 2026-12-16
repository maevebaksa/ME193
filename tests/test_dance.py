import itertools
import json
from pathlib import Path

import pytest

from me193.robot.runtime import RobotRuntime
from me193.robot.standing import dance_pose, standing_pose


@pytest.fixture
def config():
    return json.loads((Path(__file__).parents[1]/'configs/robot-forward120.json').read_text())


def test_stance_and_knee_directions(config):
    neutral = dance_pose(config)
    stand = standing_pose(config)
    assert len(neutral) == 8 and all(q == stand[n] for n,q in neutral.items())
    right = dance_pose(config, sway=1)
    bow = dance_pose(config, bow=1)
    assert right['fr_knee'] > neutral['fr_knee'] > right['fl_knee']
    assert bow['fl_knee'] > neutral['fl_knee'] > bow['rl_knee']
    for trim in (-5, 5):
        config['foot_lift_mm'] = dict.fromkeys(('fl','fr','rl','rr'), trim)
        for axes in itertools.product((-1,0,1),repeat=3):
            dance_pose(config,*axes)
    config['joints']['fl_knee']['max_rad'] = 1.
    with pytest.raises(ValueError):
        dance_pose(config)


def test_dance_lifecycle(config):
    now = 0.
    robot = RobotRuntime(config, [], clock=lambda:now)
    def advance(count):
        nonlocal now
        for _ in range(count):
            now += .02
            robot.last_seen = now
            robot.tick()
    with pytest.raises(ValueError):
        robot.dispatch('dance_stand', {})
    robot.dispatch('arm', {})
    robot.dispatch('dance_stand', {})
    assert not robot.telemetry()['dance_ready']
    with pytest.raises(ValueError):
        robot.dispatch('dance', {})
    advance(255)
    assert robot.telemetry()['dance_ready']
    with pytest.raises(ValueError):
        robot.dispatch('dance', {'height':float('nan')})
    positions = robot.hardware.positions
    neutral = positions.copy()
    robot.dispatch('dance', {'height':-1})
    advance(1)
    assert 0 < positions['fl_knee'] - neutral['fl_knee'] <= .02401
    robot.dispatch('manual', {})
    frozen = positions.copy()
    advance(5)
    assert positions == frozen
    robot.dispatch('dance', {})
    advance(5)
    assert positions == neutral
    robot.dispatch('dance', {'height':1})
    advance(20)
    assert positions['rr_knee'] < neutral['rr_knee']
    assert robot.dance_target is None
    robot.dispatch('estop', {})
    assert not robot.telemetry()['dance_ready']
    assert not robot.armed


def test_inverted_26_stance_and_controls(config):
    from me193.leg_coordinates import planar_fk
    from me193.robot.standing import trot_stance

    gait = json.loads((Path(__file__).parents[1]/'gaits/forward120/inverted-wide.json').read_text())
    now = 0.
    robot = RobotRuntime(config, [gait], clock=lambda:now)
    robot.dispatch('arm', {})
    robot.dispatch('dance_stand', {})
    for _ in range(255):
        now += .02
        robot.last_seen = now
        robot.tick()
    base = trot_stance(config, gait)
    assert robot.inverted_ready and robot.telemetry()['dance_ready']
    assert all(robot.hardware.positions[n] == q for n,q in base.items())
    robot.dispatch('dance', {'height':-1})
    assert all(robot.dance_target[n] < base[n] for n in base if n.endswith('_knee'))
    robot.dispatch('dance', {'sway':1})
    assert robot.dance_target['fl_knee'] < base['fl_knee']
    assert robot.dance_target['fr_knee'] > base['fr_knee']
    robot.dispatch('dance', {})
    assert robot.dance_target == base
    for trim in (-5, 5):
        config['foot_lift_mm'] = dict.fromkeys(('fl','fr','rl','rr'), trim)
        stance = trot_stance(config, gait)
        for axes in itertools.product((-1,0,1),repeat=3):
            pose = dance_pose(config,*axes,gait=gait)
            for leg in config['foot_lift_mm']:
                h,k = leg+'_hip',leg+'_knee'
                assert pose[h] < 0 and pose[k] < 0
                x,y = planar_fk(pose[h],pose[k])
                x0,y0 = planar_fk(stance[h],stance[k])
                assert x == pytest.approx(x0)
                assert y >= y0-.0040001
    with pytest.raises(ValueError, match='26'):
        dance_pose(config,gait=dict(gait,id='hardware-outward120-inverted-trot'))

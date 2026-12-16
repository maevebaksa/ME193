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

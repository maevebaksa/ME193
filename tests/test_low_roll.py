"""Regression checks for the 08-derived straight trot and offline replay."""
import json

import pytest

from me193.leg_coordinates import planar_fk
from me193.robot.trot_entry import STAGED_IDS
from scripts.optimize_roll import SOURCE, GRID, WINNER, build
from scripts.trot_replay import Replay


def test_low_roll_is_separate_and_symmetric():
    base = json.loads(SOURCE.read_text())
    gait = build(GRID[WINNER])
    assert base == build(None)
    assert gait['id'] != base['id'] and gait['id'] in STAGED_IDS
    assert gait['metadata']['source_gait_id'] == base['id']
    assert not gait['metadata']['allow_turning']
    assert gait['frequency_hz'] == base['frequency_hz']
    frames = gait['trajectory']['frames']
    old = base['trajectory']['frames']
    def xy(f, leg):
        return planar_fk(f['positions'][leg+'_hip'], f['positions'][leg+'_knee'])
    for i, f in enumerate(frames):
        for arm in ('arm_l','arm_r'):
            assert f['positions'][arm] == old[i]['positions'][arm]
        for end in 'fr':
            left = xy(f,end+'l')
            right = xy(f,end+'r')
            assert left == pytest.approx(xy(frames[(i+48)%96],end+'r'),abs=1e-8)
            assert left[0] == pytest.approx(xy(old[(i+4)%96],end+'l')[0]-.014)
            # Opposing side corrections sum to zero at each frame.
            lift = sum(.247-xy(old[i],end+side)[1] for side in 'lr')
            assert left[1]+right[1] == pytest.approx(.494-lift*13/14)


def test_simulated_lag_uses_adaptive_tracking():
    replay = Replay(build(GRID[WINNER]),.5)
    fixed = dict(replay.runtime.hardware.positions)
    for i in range(50):
        replay(i*.02,fixed)
    assert replay.low < 1

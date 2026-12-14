import json
from pathlib import Path

import pytest

from me193.gait_catalog import fixed_foot_catalog
from me193.leg_coordinates import planar_fk
from me193.robot.trot_entry import STAGED_IDS


def test_fixed_skids_alternating_pads():
    root = Path(__file__).resolve().parents[1]
    config = json.loads((root/'configs/robot-forward120.json').read_text())
    gait = dict(fixed_foot_catalog(root/'gaits/forward120', config))['19  Dog paddle']
    assert gait['id'] in STAGED_IDS
    assert gait['trajectory']['front_only']
    frames = gait['trajectory']['frames']

    def tip(i, leg):
        q = frames[i % len(frames)]['positions']
        return planar_fk(q[leg+'_hip'], q[leg+'_knee'])

    for i in range(200):
        for leg in ('rl', 'rr'):
            assert tip(i, leg) == pytest.approx((.045, .247))
        assert tip(i, 'fl') == pytest.approx(tip(i+100, 'fr'))
        assert max(tip(i, 'fl')[1], tip(i, 'fr')[1]) == pytest.approx(.247)
    assert tip(0, 'fl')[1] == pytest.approx(.247)
    assert tip(36, 'fl')[1] == pytest.approx(.215)
    assert tip(72, 'fl')[0] > tip(0, 'fl')[0]

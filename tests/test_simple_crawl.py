"""Check the actual catalog trajectory, including the wrap to the next step."""
import json
from pathlib import Path

import pytest

from me193.gait_catalog import fixed_foot_catalog
from me193.leg_coordinates import outward_sign, planar_fk

ROOT = Path(__file__).resolve().parents[1]


def test_simple_crawl_support_and_forward_shift():
    config = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    gait = dict(fixed_foot_catalog(ROOT/'gaits/forward120', config))['18  Simple crawl']
    frames = gait['trajectory']['frames']
    order = ('rl', 'fl', 'rr', 'fr')

    def tip(i, leg):
        p = frames[i % len(frames)]['positions']
        x, down = planar_fk(p[leg+'_hip'], p[leg+'_knee'])
        return outward_sign(leg)*x, down

    for slot, swing in enumerate(order):
        start = slot*40
        for leg in order:
            x0, depth = tip(start, leg)
            assert depth == pytest.approx(.247)
            for i in range(start, start+41):
                x, down = tip(i, leg)
                if leg != swing or i >= start+28:
                    assert down == pytest.approx(.247)
                if leg != swing and i <= start+28:
                    assert x == pytest.approx(x0)
            assert tip(start+28, leg)[0]-x0 == pytest.approx(.032 if leg == swing else 0)
            assert tip(start+40, leg)[0]-tip(start+28, leg)[0] == pytest.approx(-.008)
        assert tip(start+12, swing)[1] == pytest.approx(.237)

import json
import math
from pathlib import Path
import pytest
from scripts.build_high_clearance_gait import build
from me193.leg_coordinates import planar_fk
from me193.shared import sample_gait

ROOT = Path(__file__).resolve().parents[1]


def test_lift_preserves_stance_stride_and_arms():
    original = json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    timing = json.loads((ROOT/'gaits/cad-clearance/four-leg-fast.json').read_text())['metadata']
    gait = build()
    assert gait == json.loads((ROOT/'gaits/forward120/four-leg-high-clearance.json').read_text())
    assert gait['frequency_hz'] == original['frequency_hz']*.8
    for old, new in zip(original['trajectory']['frames'], gait['trajectory']['frames']):
        for arm in ('arm_l','arm_r'):
            assert old['positions'][arm] == new['positions'][arm]
        for leg, offset in timing['leg_phase_cycles'].items():
            phase = (new['phase']+offset)%1
            a = [old['positions'][leg+'_'+part] for part in ('hip','knee')]
            b = [new['positions'][leg+'_'+part] for part in ('hip','knee')]
            x, down = planar_fk(*a)
            nx, nd = planar_fk(*b)
            assert nx == pytest.approx(x, abs=1e-12)
            if phase <= timing['duty_factor']:
                assert a == b
            else:
                u = (phase-timing['duty_factor'])/(1-timing['duty_factor'])
                assert down-nd == pytest.approx(.020*math.sin(math.pi*u)**2, abs=1e-12)
    for i in range(1000):
        q = sample_gait(gait, i/1000/gait['frequency_hz'])
        assert all(abs(value)<=math.radians(120) for value in q.values())

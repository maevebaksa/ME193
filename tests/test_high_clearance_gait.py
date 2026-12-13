import json
import math
from pathlib import Path
import pytest
from scripts.build_high_clearance_gait import build, original_trot
from scripts.configure_forward120 import equivalent
from me193.leg_coordinates import planar_fk
from me193.shared import sample_gait

ROOT = Path(__file__).resolve().parents[1]


def test_straight_trot_support_preserves_timing_and_arms():
    original = original_trot()
    timing = json.loads((ROOT/'gaits/cad-clearance/four-leg-fast.json').read_text())['metadata']
    gait = build()
    assert equivalent(gait, json.loads((ROOT/'gaits/forward120/four-leg-high-clearance.json').read_text()))
    assert gait['frequency_hz'] == original['frequency_hz']
    assert not gait['metadata']['allow_turning']
    peaks = dict.fromkeys(('rl','rr'), 0.)
    for old, new in zip(original['trajectory']['frames'], gait['trajectory']['frames']):
        for arm in ('arm_l','arm_r'):
            assert old['positions'][arm] == new['positions'][arm]
        for leg, offset in timing['leg_phase_cycles'].items():
            phase = (new['phase']+offset)%1
            a = [old['positions'][leg+'_'+part] for part in ('hip','knee')]
            b = [new['positions'][leg+'_'+part] for part in ('hip','knee')]
            x, down = planar_fk(*a)
            nx, nd = planar_fk(*b)
            assert nx == pytest.approx(.09 + (x-.09)*gait['metadata']['stride_scale'], abs=1e-12)
            level = .244 + (down-.244)*gait['metadata']['lift_scale']
            if nd > level+1e-10:
                assert leg in peaks and phase <= timing['duty_factor']
                assert (phase+.5)%1 > timing['duty_factor']
                peaks[leg] = max(peaks[leg], nd-level)
            else:
                assert nd == pytest.approx(level, abs=1e-12)
    for peak in peaks.values():
        assert peak == pytest.approx(.001*gait['metadata']['rear_support_mm'], abs=.00001)
    for i in range(1000):
        q = sample_gait(gait, i/1000/gait['frequency_hz'])
        assert all(abs(value)<=math.radians(120) for value in q.values())

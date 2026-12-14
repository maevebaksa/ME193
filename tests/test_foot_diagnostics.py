import json
from pathlib import Path

import pytest

from me193.foot_diagnostics import LEGS, apply_trims, lift_test
from me193.leg_coordinates import planar_fk
from me193.robot.runtime import RobotRuntime
from me193.robot.standing import standing_pose
from me193.shared import sample_gait

ROOT = Path(__file__).resolve().parents[1]


def xy(p, leg):
    return planar_fk(p[leg+'_hip'], p[leg+'_knee'])


@pytest.mark.parametrize('leg', LEGS)
def test_stationary_cycle(tmp_path, leg):
    config = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    path = tmp_path/'robot.json'
    config['gait_speed_scale'] = 1
    r = RobotRuntime(config, [], config_path=path)
    trims = dict.fromkeys(LEGS, 0)
    trims['fr'] = 1
    r.dispatch('foot_lift_mm', trims)
    assert json.loads(path.read_text())['joints'] == config['joints']
    now = 0.
    r = RobotRuntime(json.loads(path.read_text()), [], clock=lambda: now)
    assert r.telemetry()['foot_lift_mm'] == trims
    g = lift_test(leg)
    r.dispatch('gait_upload', {'gait':g})
    r.dispatch('gait_select', {'id':g['id']})
    r.dispatch('arm', {})
    stand = standing_pose(r.config)
    r.hardware.move(stand)
    r.dispatch('manual', {'forward':1})
    with pytest.raises(ValueError):
        r.dispatch('foot_lift_mm', trims)
    for i in range(1,301):
        now = i/50
        r.last_seen = now
        r.tick()
        for limb in LEGS:
            x, down = xy(r.hardware.positions, limb)
            baseline = .199 if limb == 'fr' else .20
            assert abs(x) < .00001
            if limb != leg or i == 300:
                assert down == pytest.approx(baseline)
            elif i == 175:
                assert down == pytest.approx(baseline-.006)


@pytest.mark.parametrize('mm', [-5,5])
def test_walking_trim_range(mm):
    config = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    config['foot_lift_mm'] = dict.fromkeys(LEGS, mm)
    for path in (ROOT/'gaits/forward120').glob('*.json'):
        g = json.loads(path.read_text())
        for i in range(200):
            targets = sample_gait(g, i/200/g['frequency_hz'])
            before = targets.copy()
            apply_trims(config, targets)
            for leg in LEGS:
                x, down = xy(before, leg)
                direction = -1 if g.get('metadata',{}).get('inverted') else 1
                assert xy(targets, leg) == pytest.approx((x,down-direction*mm/1000))
            for name, q in targets.items():
                j = config['joints'][name]
                assert j['min_rad'] <= q <= j['max_rad']

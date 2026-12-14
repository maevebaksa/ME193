import json
from pathlib import Path

import pytest

from me193.gait_catalog import fingerprint, fixed_foot_catalog
from me193.leg_coordinates import planar_fk
from me193.robot.runtime import RobotRuntime
from me193.robot.standing import standing_pose
from me193.shared import sample_gait
from scripts.build_inverted import build, path

ROOT = Path(__file__).resolve().parents[1]


def test_d_arc_is_tangent_at_both_ends():
    for edge in (.54, 1.):
        dt = 1e-5
        a,b,c = [path(t%1) for t in (edge-dt,edge,edge+dt)]
        for i in range(2):
            assert (b[i]-a[i])/dt == pytest.approx((c[i]-b[i])/dt,abs=.001)
    assert path(.77) == pytest.approx((0.,10.))


def test_d_reduces_peak_command_jerk():
    def peak(gait):
        frames = [sample_gait(gait,i/50) for i in range(45)]
        values = []
        for joint in gait['joints']:
            q = [f[joint] for f in frames]
            for _ in range(3):
                q = [(v-q[i-1])/.02 for i,v in enumerate(q)]
            values.extend(map(abs,q))
        return max(values)
    assert peak(build(True)) < .65*peak(build(False))


@pytest.mark.parametrize('smooth',[False,True])
def test_inverted_stand_and_drive(smooth):
    cfg = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    cfg.update(foot_lift_mm={'fl':2.},gait_speed_scale=1.)
    gaits = dict(fixed_foot_catalog(ROOT/'gaits/forward120',cfg))
    gait = gaits['21  Inverted D' if smooth else '20  Inverted trot']
    assert fingerprint(gait)==fingerprint(build(smooth))
    now = [0.]
    r = RobotRuntime(cfg,list(gaits.values()),clock=lambda:now[0])
    def advance(n):
        for _ in range(n):
            now[0]+=.02
            r.last_seen=now[0]
            r.tick()
    r.dispatch('arm',{})
    r.hardware.move(standing_pose(cfg))
    r.dispatch('gait_run',dict(id=gait['id'],fingerprint=fingerprint(gait),run=True))
    assert not r.steps
    with pytest.raises(ValueError,match='Trot Stand'):
        r.dispatch('manual',{'forward':1})
    with pytest.raises(ValueError,match='Trot Stand'):
        r.dispatch('startup',{})
    r.dispatch('trot_stand',{})
    advance(255)
    q = r.hardware.positions
    assert planar_fk(q['fl_hip'],q['fl_knee'])[1]==pytest.approx(-.283)
    for direction in (1,-1):
        r.dispatch('manual',{'forward':direction})
        advance(45)
        assert all(q[l+'_knee']<0 for l in ('fl','fr','rl','rr'))
    r.dispatch('disarm',{})
    r.dispatch('arm',{})
    with pytest.raises(ValueError,match='Trot Stand'):
        r.dispatch('manual',{'forward':1})
    r.dispatch('gait_select',{'id':gaits['07  Tall trot']['id']})
    with pytest.raises(ValueError,match='upright'):
        r.dispatch('manual',{'forward':1})

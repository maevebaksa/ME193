import json
from pathlib import Path

import pytest

from me193.gait_catalog import fingerprint, fixed_foot_catalog
from me193.leg_coordinates import planar_fk
from me193.robot.runtime import RobotRuntime
from me193.robot.standing import standing_pose
from me193.shared import sample_gait
from scripts.build_inverted import high_step_gaits, build, path, fast, turn, traction, tight_turn, wide, tucked, demo_gaits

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


@pytest.mark.parametrize('label,expected,axis', [
    ('20  Inverted trot', build(False), 'forward'),
    ('21  Inverted D', build(), 'forward'),
    ('22  Inverted fast D', fast(), 'forward'),
    ('23  Inverted pivot', turn(), 'turn'),
    ('24  Inverted traction', traction(), 'forward'),
    ('25  Inverted tight pivot', tight_turn(), 'turn'),
    ('26  Inverted wide D', wide(), 'forward'),
    ('31  Inverted rear tuck', tucked(), 'forward'),
    *zip(['32  Inverted steady D','33  Inverted drive D','34  Inverted split pivot',
          '35  Inverted counter pivot','36  Inverted glide D',
          '37  Inverted low pivot','38  Inverted compact pivot','39  Inverted clear D',
          '40  Inverted reach D','41  Inverted sweep pivot','42  Inverted broad pivot',
          '43  Inverted sweep walk','44  Inverted short sweep',
          '45  Inverted wide plus','46  Inverted low sweep'],
         demo_gaits(),['forward','forward','turn','turn','forward','turn','turn','forward','forward','turn','turn','forward','forward','forward','turn'],strict=True),
])
def test_inverted_stand_and_drive(label,expected,axis):
    cfg = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    cfg.update(foot_lift_mm={'fl':2.},gait_speed_scale=1.)
    gaits = dict(fixed_foot_catalog(ROOT/'gaits/forward120',cfg))
    gait = gaits[label]
    assert fingerprint(gait)==fingerprint(expected)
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
        r.dispatch('manual',{axis:1})
    with pytest.raises(ValueError,match='Trot Stand'):
        r.dispatch('startup',{})
    r.dispatch('trot_stand',{})
    advance(255)
    q = r.hardware.positions
    depth = expected['metadata']['stance_mm']
    assert planar_fk(q['fl_hip'],q['fl_knee'])[1]==pytest.approx(-(depth-2)/1000)
    for direction in (1,-1):
        r.dispatch('manual',{axis:direction})
        advance(45)
        assert all(q[l+'_knee']<0 for l in ('fl','fr','rl','rr'))
    r.dispatch('disarm',{})
    r.dispatch('arm',{})
    with pytest.raises(ValueError,match='Trot Stand'):
        r.dispatch('manual',{axis:1})
    r.dispatch('gait_select',{'id':gaits['07  Tall trot']['id']})
    with pytest.raises(ValueError,match='upright'):
        r.dispatch('manual',{'forward':1})


@pytest.mark.parametrize('gait',[turn(),tight_turn(),*(g for g in demo_gaits() if g["metadata"].get("pivot_direction"))])
def test_pivot_mirrors_without_reversing_swing(gait):
    for i in range(90):
        t = i/90/gait['frequency_hz']
        left = sample_gait(gait,t,command='left')
        right = sample_gait(gait,t,command='right')
        for end in ('f','r'):
            for joint in ('_hip','_knee'):
                assert left[end+'l'+joint] == pytest.approx(right[end+'r'+joint])
                assert left[end+'r'+joint] == pytest.approx(right[end+'l'+joint])
    q = sample_gait(gait,(22/90)/gait['frequency_hz'],command='left')
    ground = -gait['metadata']['stance_mm']/1000
    assert planar_fk(q['fl_hip'],q['fl_knee'])[1] == pytest.approx(ground)
    assert planar_fk(q['fr_hip'],q['fr_knee'])[1] > ground+.003


@pytest.mark.parametrize('gait,depth', [(traction(),282), (wide(),280)])
def test_trim_and_imu_reach_through_d_arc(gait, depth):
    from me193.foot_diagnostics import LEGS, apply_trims
    from me193.robot.imu import level

    cfg = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    cfg['foot_lift_mm'] = dict.fromkeys(LEGS, -5)
    assert gait['metadata']['stance_mm'] == depth
    # Exercise both the stored samples and the interpolated swing overshoot.
    for i in range(360):
        q = sample_gait(gait, i/360/gait['frequency_hz'])
        apply_trims(cfg, q)
        for roll in (-.2, .2):
            corrected = level(cfg, q, (1., roll, 0.), 1.)
            for leg in LEGS:
                hip, knee = leg+'_hip', leg+'_knee'
                x, y = planar_fk(q[hip], q[knee])
                delta = .002 if (leg[1]=='l') == (roll < 0) else -.002
                assert planar_fk(corrected[hip],corrected[knee]) == pytest.approx((x,y+delta))
                assert corrected[knee] < 0


@pytest.mark.parametrize('gait',list(high_step_gaits()))
def test_high_step_limits(gait):
    from me193.foot_diagnostics import apply_trims, LEGS
    cfg = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    cfg['foot_lift_mm'] = dict.fromkeys(LEGS,gait['metadata']['min_trim_mm'])
    frames = gait['trajectory']['frames']
    for i,frame in enumerate(frames):
        q = frame['positions']
        apply_trims(cfg,q.copy())
        for leg in LEGS:
            x,y = planar_fk(q[leg+'_hip'],q[leg+'_knee'])
            assert x > .005 and y < -.26
        for joint,value in q.items():
            assert abs(value-frames[i-1]['positions'][joint])*len(frames)*gait['frequency_hz'] <= 5
    cfg['foot_lift_mm']['fl'] = -5
    r = RobotRuntime(cfg,[gait])
    r.dispatch('arm',{})
    with pytest.raises(ValueError,match='FL trim'):
        r.dispatch('trot_stand',{})


@pytest.mark.parametrize('gait',[fast(),traction(),wide(),*list(high_step_gaits())[:2]])
def test_backwards_swaps_front_and_rear(gait):
    for i in range(90):
        t = (i+.3)/90/gait['frequency_hz']
        forward = sample_gait(gait,t)
        backward = sample_gait(gait,t,command='backward')
        for joint in forward:
            source = {'f':'r','r':'f','a':'a'}[joint[0]]+joint[1:]
            assert backward[joint] == pytest.approx(forward[source])


def test_tucked_retraces_each_joint():
    gait = tucked()
    for i in range(90):
        t = (i+.3)/90/gait['frequency_hz']
        forward = sample_gait(gait,-t)
        backward = sample_gait(gait,t,command='backward')
        assert backward == pytest.approx(forward)


def test_tuck_only_shifts_rear_contacts():
    original, new = wide(), tucked()
    for i in range(90):
        q, r = [sample_gait(g,i/150) for g in (original,new)]
        for leg in ('fl','fr','rl','rr'):
            x,y = planar_fk(q[leg+'_hip'],q[leg+'_knee'])
            shift = .076 if leg.startswith('r') else 0.
            assert planar_fk(r[leg+'_hip'],r[leg+'_knee']) == pytest.approx((x-shift,y))


def test_tucked_reach_and_slew():
    from me193.foot_diagnostics import LEGS,apply_trims
    cfg=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    gait=tucked()
    for trim in (-5,0,5):
        cfg['foot_lift_mm']=dict.fromkeys(LEGS,trim)
        for i in range(360):
            q=sample_gait(gait,i/600)
            apply_trims(cfg,q)
            for joint,v in q.items():
                spec=cfg['joints'][joint]
                assert spec['min_rad'] <= v <= spec['max_rad']
    frames=gait['trajectory']['frames']
    for i,f in enumerate(frames):
        for name,value in f['positions'].items():
            assert abs(value-frames[i-1]['positions'][name])*150 <= 5


def test_reverse_in_place_mid_swing():
    gait = tucked()
    from scripts.trot_replay import Replay
    replay = Replay(gait,1.)
    r = replay.runtime
    history = [replay(i*.02,r.hardware.positions.copy()) for i in range(1,24)]
    r.dispatch('manual',{'forward':-1})
    for i in range(24,46):
        q = replay(i*.02,r.hardware.positions.copy())
        assert q == pytest.approx(history[45-i],abs=1e-7)
    assert r.phase_time == pytest.approx(.02)


@pytest.mark.parametrize('index,depth_m', [(4,.267),(7,.264)])
def test_glide_lifts_both_front_feet_early_with_trim_headroom(index,depth_m):
    from me193.foot_diagnostics import apply_trims
    g = list(demo_gaits())[index]
    cfg = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    cfg['foot_lift_mm'] = dict.fromkeys(('fl','fr','rl','rr'), -4)
    for leg,shift in [('fl',0.),('fr',.5)]:
        def depth(phase):
            q = sample_gait(g, ((phase+shift)%1)*.6)
            return -planar_fk(q[leg+'_hip'],q[leg+'_knee'])[1]
        assert depth(.54) < .2795
        assert depth(.75) == pytest.approx(depth_m,abs=.0001)
    for i in range(360):
        q = sample_gait(g,i/360*.6)
        apply_trims(cfg,q)
        for leg in ('fl','fr','rl','rr'):
            x,y = planar_fk(q[leg+'_hip'],q[leg+'_knee'])
            assert x*x+(y-.002)**2 < .3031**2


@pytest.mark.parametrize('gait',list(demo_gaits())[8:])
def test_long_stroke_trim_and_leveling_headroom(gait):
    from me193.foot_diagnostics import LEGS, apply_trims
    cfg = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    cfg['foot_lift_mm'] = dict.fromkeys(LEGS,gait['metadata'].get('min_trim_mm',-5))
    for i in range(360):
        q = sample_gait(gait,i/360*.6)
        apply_trims(cfg,q)
        for leg in LEGS:
            x,y = planar_fk(q[leg+'_hip'],q[leg+'_knee'])
            assert x*x+(y-.002)**2 < .3031**2

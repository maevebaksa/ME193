import json
from pathlib import Path
import pytest
from me193.robot.runtime import RobotRuntime

ROOT=Path(__file__).resolve().parents[1]


def test_completed_stand_resets_phase_and_ignores_stick_until_finished():
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    gait=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    now=[0.];runtime=RobotRuntime(config,[gait],clock=lambda:now[0])
    runtime.dispatch('arm',{});runtime.phase_time=1.7
    runtime.dispatch('home',{});runtime.tick()
    pose=dict(runtime.hardware.positions)
    runtime.dispatch('manual',{'forward':1})
    assert runtime.stand_in_progress and runtime.manual['forward']==0
    assert runtime.hardware.positions==pose
    with pytest.raises(ValueError,match='Stand'):runtime.dispatch('servo',{'joint':'fl_hip','position_rad':0})
    for _ in range(260):
        now[0]+=.02;runtime.last_seen=now[0];runtime.tick()
    assert not runtime.stand_in_progress and runtime.phase_time==0
    runtime.dispatch('manual',{'forward':.5})
    assert runtime.manual['forward']==.5


def test_disarm_always_interrupts_stand():
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    runtime=RobotRuntime(config,[])
    runtime.dispatch('arm',{});runtime.dispatch('home',{})
    runtime.dispatch('disarm',{})
    assert not runtime.armed and not runtime.stand_in_progress


@pytest.mark.parametrize('slug',['four-leg-fast','four-leg-speed','four-leg-high-clearance','tall-trot','quick-trot','pivot-left','pivot-right','bank-left','bank-right','banked-pivot','low-roll','split-trot','level-trot','stride-trot','simple-crawl'])
def test_trot_stand_holds_level_start_and_keeps_arm(slug):
    from me193.leg_coordinates import planar_fk
    c=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    c['foot_lift_mm']={'fr':1}
    g=json.loads((ROOT/f'gaits/forward120/{slug}.json').read_text())
    now=[0.]
    r=RobotRuntime(c,[g],clock=lambda:now[0])
    r.dispatch('arm',{})
    r.hardware.move({'arm_l':.25})
    r.dispatch('manual',{'forward':1})
    r.dispatch('trot_stand',{})
    r.tick()
    assert r.stand_in_progress
    for i in range(260):
        now[0]+=.02
        r.last_seen=now[0]
        r.tick()
    assert not r.stand_in_progress and not r.steps and not r.step_command and not r.phase_time
    assert r.hardware.positions['arm_l']==.25
    for leg in ('fl','fr','rl','rr'):
        def xy(p):return planar_fk(p[leg+'_hip'],p[leg+'_knee'])
        x,z=xy(g['trajectory']['frames'][0]['positions'])
        assert xy(r.hardware.positions)==pytest.approx((x,z-(.001 if leg=='fr' else 0)))


@pytest.mark.parametrize('side',['left','right'])
def test_pivot_direction_and_stand_entry(side):
    from me193.gait_catalog import fingerprint
    from me193.shared import sample_gait
    from me193.robot.standing import standing_pose
    c=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    c['gait_speed_scale']=.5
    now=[0.]
    def gait(s):
        return json.loads((ROOT/f'gaits/forward120/pivot-{s}.json').read_text())
    g=gait(side)
    r=RobotRuntime(c,[g],clock=lambda:now[0])
    other='right' if side=='left' else 'left'
    mirror=gait(other)
    for i in range(96):
        t=i/96
        assert sample_gait(g,t,side)==pytest.approx(sample_gait(g,t))
        assert sample_gait(g,t,other)==pytest.approx(sample_gait(mirror,t))
    r.dispatch('arm',{})
    r.hardware.move(standing_pose(c))
    payload=dict(id=g['id'],fingerprint=fingerprint(g),run=True)
    r.dispatch('gait_run',payload)
    assert r.stand_in_progress and len(r.steps)==2
    def tick(count):
        for _ in range(count):
            now[0]+=.02
            r.last_seen=now[0]
            r.tick()
    tick(200)
    assert r.step_command=='wait' and r.phase_time==0
    tick(170)
    assert not r.stand_in_progress and not r.steps and r.step_command is None
    assert r.phase_time==pytest.approx(1.,abs=.011)
    r.dispatch('gait_run',payload)
    assert not r.stand_in_progress
    tick(20)
    r.dispatch('estop',{})
    assert not r.armed and not r.steps


def test_pause_cancels_turn_queued_after_setup():
    from me193.gait_catalog import fingerprint
    c=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    g=json.loads((ROOT/'gaits/forward120/pivot-left.json').read_text())
    r=RobotRuntime(c,[g])
    r.dispatch('arm',{})
    r.dispatch('gait_run',dict(id=g['id'],fingerprint=fingerprint(g),run=True))
    r.tick()
    r.dispatch('manual',{})
    assert not r.steps and r.step_command=='wait'


@pytest.mark.parametrize('side', ['left', 'right'])
def test_bank_extends_only_outside_pair(side):
    from math import sin, pi
    from me193.leg_coordinates import planar_fk
    from scripts.build_banked_trot import bank
    from scripts.build_high_clearance_gait import original_trot
    source = original_trot()
    g = bank(side)
    assert g['frequency_hz'] == source['frequency_hz']
    for leg in ('fl', 'fr', 'rl', 'rr'):
        def depth(frame):
            p = frame['positions']
            return planar_fk(p[leg+'_hip'], p[leg+'_knee'])[1]*1000
        zs = [depth(f) for f in source['trajectory']['frames']]
        for z, f in zip(zs, g['trajectory']['frames'], strict=True):
            level = 244 - 10*(max(zs)-z)/(max(zs)-min(zs))
            extra = 3*sin(2*pi*f['phase'])**2 if leg[1] != side[0] else 0
            assert depth(f) == pytest.approx(level + extra)


def test_banked_pivot_mirrors_and_rotates_during_lift():
    from scripts.build_pivots import pivot
    from me193.shared import sample_gait
    from me193.leg_coordinates import planar_fk
    g = pivot('left', banked=True)
    right = pivot('right', banked=True)
    for i in range(192):
        t = i/192
        for cmd in ('right', 'backward'):
            assert sample_gait(g,t,cmd) == pytest.approx(sample_gait(right,t))
    for t, swing, support in ((.25,'fr','rr'), (.75,'rr','fr')):
        def foot(time, leg):
            p = sample_gait(g,time)
            return planar_fk(p[leg+'_hip'], p[leg+'_knee'])
        assert foot(t,swing)[1] == pytest.approx(.241)
        assert foot(t,support)[1] == pytest.approx(.249)
        # Most travel must occur by maximum clearance.
        assert abs(foot(t,support)[0]-foot(t-.25,support)[0]) > .028

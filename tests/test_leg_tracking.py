import json
import math
from pathlib import Path

import pytest

from me193.robot import leg_tracking
from me193.robot.hardware import DryRunHardware
from me193.robot.runtime import RobotRuntime
from me193.robot.standing import standing_pose

ROOT = Path(__file__).resolve().parents[1]


class Port:
    out_waiting = 0
    data = b''

    def fileno(self):
        return 10

    @property
    def in_waiting(self):
        return len(self.data)

    def write(self, fd, data):
        assert len(data)==6 and data[:2]==b'UU' and sum(data[2:])%256==255
        self.address=data[2]
        return len(data)

    def reply(self, angle=120, address=None):
        raw=round(angle/.24)
        packet=bytes([85,85,address or self.address,5,28,raw&255,raw>>8])
        self.data=packet+bytes([(~sum(packet[2:]))&255])

    def read(self, fd, count):
        assert count and count<=len(self.data)
        data,self.data=self.data[:count],self.data[count:]
        return data


@pytest.fixture
def rig(monkeypatch):
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    port=Port()
    monkeypatch.setattr(leg_tracking,'os',port)
    hw=DryRunHardware(config)
    hw.tracking=leg_tracking.LegTracking(port,config['joints'])
    return hw,hw.tracking,port


def test_malformed_and_absent_feedback_does_not_trip(rig):
    hw,t,port=rig
    for i in range(50):
        t.request(hw.positions,.02*i)
        if i%4==0:port.reply(address=51)
        if i%4==1:
            port.reply()
            port.data=port.data[:-1]+bytes([port.data[-1]^1])
        if i%4==2:port.data=b'UU'
        t.collect(.02*i+.02)
    assert not t.samples and t.status(1.)['missing'] and not t.fault
    port.out_waiting=500
    for i in range(12):t.request(hw.positions,1+i*.02)
    assert t.status(1.24)['degraded'] and not t.pending


def test_recent_interpolation_and_calibration_direction(rig):
    hw,t,port=rig
    for i in range(36):
        n=t.order[t.index]
        hw.positions[n]=math.radians(20)
        t.request(hw.positions,i*.02)
        j=hw.config['joints'][n]
        port.reply(j['zero_deg']+20*j['direction'])
        t.collect(i*.02+.02)
    assert len(t.samples)==8 and all(abs(s['error_deg'])<.13 for s in t.samples.values())
    hw.positions['fr_knee']=math.radians(30)
    t.request(hw.positions,.72)
    port.reply(140)
    t.collect(.74)
    assert abs(t.samples['fr_knee']['excess_deg'])<=.12 and not t.fault


def test_tracking_pauses_and_latches_without_releasing(rig):
    hw,t,port=rig
    now=[0.]
    g=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    r=RobotRuntime(hw.config,[g],hardware=hw,clock=lambda:now[0])
    r.dispatch('arm',{})
    hw.move(standing_pose(hw.config))
    r.dispatch('manual',{'forward':1})
    for i in range(80):
        now[0]+=.02
        r.last_seen=now[0]
        r.tick()
        if t.fault:break
        if t.pending:
            port.reply(110 if port.address==22 else hw.bus[port.address])
    assert t.fault=='fr_knee' and r.armed and hw.armed and not any(r.manual.values())
    assert r.telemetry()['tracking']['fault']=='fr_knee'
    with pytest.raises(ValueError,match='Tracking fault'):
        r.dispatch('manual',{'forward':1})
    r.dispatch('startup',{})
    assert t.fault is None and r.stand_in_progress
    r.dispatch('estop',{})
    assert not hw.armed


def test_tall_trot_geometry_and_full_cycle(rig):
    from me193.leg_coordinates import planar_fk
    from me193.gait_catalog import fingerprint
    hw,t,port=rig
    g=json.loads((ROOT/'gaits/forward120/tall-trot.json').read_text())
    source=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    assert g['frequency_hz']==source['frequency_hz']
    for leg in ('fl','fr','rl','rr'):
        coords=[planar_fk(p[leg+'_hip'],p[leg+'_knee']) for f in g['trajectory']['frames'] for p in [f['positions']]]
        assert min(x for x,z in coords)==pytest.approx(.052)
        assert max(x for x,z in coords)==pytest.approx(.137)
        assert max(z for x,z in coords)==pytest.approx(.247)
    now=[0.]
    r=RobotRuntime(hw.config,[g],clock=lambda:now[0])
    r.gait_speed_scale=.5
    r.dispatch('arm',{})
    r.hardware.move(standing_pose(hw.config))
    payload=dict(id=g['id'],fingerprint=fingerprint(g),run=True)
    r.dispatch('gait_run',payload)
    for i in range(260):
        now[0]+=.02
        r.last_seen=now[0]
        r.tick()
        if i==50:assert r.trot_entry and not r.phase_time
    assert r.phase_time==pytest.approx(1/g['frequency_hz'],abs=.011)
    assert r.step_command is None and not r.trot_entry
    r.dispatch('gait_run',payload)
    now[0]+=.02
    r.tick()
    assert r.phase_time>0 and not r.trot_entry


def test_warning_keeps_walking_and_expires(rig):
    hw,t,port=rig
    t.mode='warning'
    for i in range(14):
        t.request(hw.positions,.02*i)
        port.reply(90 if port.address==22 else 120)
        t.collect(.02*i+.02)
        t.advance(.02)
        if i<12:assert not t.status(i*.02)['warning']
    assert t.status(.3)['warning']=='fr_knee'
    assert t.factor==1 and not t.fault and not t.status(2.)['warning']


def test_adaptive_only_recovers_after_all_lagging_joints_catch_up(rig):
    hw,t,port=rig
    t.mode='adaptive'
    for i in range(60):
        t.request(hw.positions,.02*i)
        late=(port.address==22 and i<15) or (port.address==12 and i<24)
        port.reply(90 if late else 120)
        t.collect(.02*i+.02)
        t.advance(.02)
        if i==5:assert t.factor==1.
        if i==7:assert t.factor==.5
        if i==24:assert t.factor==.25 and 'fr_knee' not in t.limits
        if i==31:assert .25<t.factor<.5
    assert not t.fault and t.factor>.5
    t.advance(1.)
    assert t.factor==1.


def test_adaptive_persistent_stall_stops(rig):
    hw,t,port=rig
    t.mode='adaptive'
    for i in range(94):
        t.request(hw.positions,.02*i)
        port.reply(90 if port.address==22 else 120)
        t.collect(.02*i+.02)
        t.advance(.02)
        if t.fault:break
    assert t.fault=='fr_knee' and 75<=i<=84


def test_tracking_mode_persisted_while_stationary(rig,tmp_path):
    hw,t,port=rig
    path=tmp_path/'robot.json'
    r=RobotRuntime(hw.config,[],hardware=hw,config_path=path)
    assert t.mode=='stop'
    r.dispatch('tracking_mode',{'mode':'adaptive'})
    config=json.loads(path.read_text())
    assert config['tracking_mode']=='adaptive'
    t.mode='warning'
    r=RobotRuntime(config,[],hardware=hw,config_path=path)
    assert t.mode=='adaptive'
    with pytest.raises(ValueError):r.dispatch('tracking_mode',{'mode':'invalid'})
    r.dispatch('arm',{})
    r.dispatch('manual',{'forward':1})
    with pytest.raises(ValueError):r.dispatch('tracking_mode',{'mode':'warning'})
    assert t.mode=='adaptive' and json.loads(path.read_text())==config
    r.dispatch('estop',{})
    assert t.mode=='adaptive' and not r.armed


def test_adaptive_preserves_cycle_and_selected_speed(rig):
    hw,t,port=rig
    now=[0.]
    g=json.loads((ROOT/'gaits/forward120/tall-trot.json').read_text())
    hw.config.update(tracking_mode='adaptive',gait_speed_scale=.5)
    r=RobotRuntime(hw.config,[g],hardware=hw,clock=lambda:now[0])
    r.dispatch('arm',{})
    hw.move(standing_pose(hw.config))
    r.dispatch('script',{'steps':[{'command':'forward','cycles':1}]})
    factors=[]
    for i in range(600):
        now[0]+=.02
        r.last_seen=now[0]
        r.tick()
        factors.append(t.factor)
        if t.pending:
            command=hw.bus[port.address]
            port.reply(command-30 if port.address==22 and (10<i<35 or 205<i<227) else command)
        if not r.step_command and not r.steps:break
    assert .25 in factors and factors[-1]==1 and not t.fault
    assert 260<i<599 and r.gait_speed_scale==.5
    assert r.phase_time==pytest.approx(1/g['frequency_hz'],abs=.011)


def test_missing_feedback_while_slowed_does_not_count_idle_time(rig):
    hw,t,port=rig
    t.mode='adaptive'
    t.observe('fr_hip',12,0.)
    t.observe('fr_hip',12,.12)
    t.advance(.02)
    assert t.factor==.5
    for _ in range(80):t.advance(.02,walking=False)
    assert not t.fault and t.factor==.5
    for _ in range(50):t.advance(.02)
    assert t.fault=='fr_hip'


def test_strict_knee_priority_and_recovery(rig):
    hw,t,port=rig
    t.mode='strict'
    assert set(t.order)==set(t.default_order)
    assert [i for i,joint in enumerate(t.order) if joint=='fr_knee']==[0,3,6,9]
    for i in range(12):
        t.request(hw.positions,i*.02)
        port.reply(110 if i==0 else 120)
        t.collect(i*.02+.02)
        t.advance(.02)
        if i<6:
            assert t.factor==.75
    assert .75<t.factor<1 and not t.limits and len(t.samples)==8
    for _ in range(20):
        t.advance(.02)
    assert t.factor==1 and not t.fault


def test_strict_progressive_knee_error(rig):
    _,t,_=rig
    t.mode='strict'
    for i,(delta,cap) in enumerate([(8,1),(9,.75),(13,.5),(16,.25)]):
        t.observe('fr_knee',-delta,.06*i)
        t.advance(.02)
        assert t.factor==cap
    for i in range(4,14):
        t.observe('fr_knee',-17,.06*i)
        t.advance(.02)
    assert t.fault=='fr_knee'

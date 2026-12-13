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

import math
from pathlib import Path
import json

import pytest

from me193.robot.imu import Complementary, Reader, level
from me193.leg_coordinates import planar_fk
from scripts.build_inverted import pose


def test_filter_gravity_gyro_shock_and_dropout():
    f = Complementary()
    still = (0, 0, 9.807)
    zero = (0, 0, 0)
    assert f.update(0,still,zero) == (0,0,0)
    assert f.update(.01,(0,20,10),(1,0,0))[1] == pytest.approx(.01)
    for i in range(2,202):
        f.update(i*.01,still,zero)
    assert abs(f.roll)<.0002
    assert f.update(3,(0,0,-9.807),zero) is None
    assert f.update(4,(-1,0,9.8),zero)[2] == pytest.approx(math.atan2(1,9.8))
    with pytest.raises(ValueError):
        f.update(5,still,(math.nan,0,0))


def test_mount():
    assert Reader([1,-2,-3]).transform((2,3,-10)) == (2,-3,10)
    for axes in ([1,2,-3],[1,1,3]):
        with pytest.raises(ValueError):
            Reader(axes)


def test_inverted_correction_sign_and_timeout():
    cfg = json.loads((Path(__file__).resolve().parents[1]/'configs/robot-forward120.json').read_text())
    q = pose(.12)
    def depth(q,leg):
        return -planar_fk(q[leg+'_hip'],q[leg+'_knee'])[1]
    for signal, longer, shorter in [((0,.18,0),'fl','fr'),((0,0,.18),'fr','rr')]:
        after = level(cfg,q,signal,.01)
        assert depth(after,longer)-depth(q,longer) == pytest.approx(.002)
        assert depth(after,shorter)-depth(q,shorter) == pytest.approx(-.002)
        assert level(cfg,q,signal,.1) == q
        assert level(cfg,q,None,.01) == q


def test_feedback_is_opt_in_and_falls_back_on_stale_samples():
    from scripts.build_inverted import fast
    from scripts.trot_replay import Replay

    def drive(enabled, timestamp):
        replay = Replay(fast(), 1.)
        runtime = replay.runtime
        if enabled is not None:
            runtime.imu = Reader([1,-2,-3])
            runtime.imu.sample = timestamp,.04,0.
            runtime.config['imu_level'] = enabled
        for i in range(1,11):
            q = replay(i*.02,runtime.hardware.positions.copy())
        return q

    baseline = drive(None,0)
    assert drive(False,.15) == baseline
    assert drive(True,-1) == baseline
    assert drive(True,.15) != baseline


def test_correction_settings_and_limits(tmp_path):
    from me193.robot.runtime import RobotRuntime
    from scripts.build_inverted import fast
    cfg = json.loads((Path(__file__).resolve().parents[1]/'configs/robot-forward120.json').read_text())
    path = tmp_path/'config.json'
    r = RobotRuntime(cfg,[fast()],clock=lambda:1.,config_path=path)
    def set_mode(mode):
        r.dispatch('imu_correction',{'strength':mode})
    with pytest.raises(ValueError,match='not ready'):
        set_mode('low')
    r.imu = Reader([1,-2,-3])
    r.imu.sample = (1.,.18,0.)
    q = pose(.12)
    def depth(targets):
        return -planar_fk(targets['fl_hip'],targets['fl_knee'])[1]
    for mode,mm in [('low',1),('normal',2),('strong',3)]:
        set_mode(mode)
        assert r.telemetry()['imu']['strength']==mode
        assert json.loads(path.read_text())['imu_strength']==mode
        assert depth(level(cfg,q,r.imu.sample,1.))-depth(q)==pytest.approx(mm/1000)
    r.imu.sample = None
    set_mode('off')
    assert not json.loads(path.read_text())['imu_level']


@pytest.mark.parametrize('identity',[0x6c,0x42])
def test_linux_imu_registers_and_units(monkeypatch,identity):
    import ctypes
    import struct
    import sys
    from types import SimpleNamespace
    from me193.robot.imu import LinuxIMU

    writes=[]
    def write(data):
        writes.append(data)
        return len(data)
    bus=SimpleNamespace(write=write)
    def ioctl(handle,request,arg):
        assert handle is bus
        if request==0x0703:
            if arg==0x6a:
                raise OSError(121,'no response')
            assert arg==0x6b
            return 0
        assert request==0x0707 and arg.count==2
        pointer,read=arg.messages[0],arg.messages[1]
        assert pointer.addr==read.addr==0x6b
        assert pointer.flags==0 and read.flags==1
        reg=ctypes.string_at(pointer.buf,1)[0]
        data={15:bytes([identity]),34:struct.pack('<6h',1000,-1000,0,0,1,-16384)}[reg]
        assert read.length==len(data)
        ctypes.memmove(read.buf,data,len(data))
        return 2
    monkeypatch.setitem(sys.modules,'fcntl',SimpleNamespace(ioctl=ioctl))
    if identity!=0x6c:
        with pytest.raises(RuntimeError,match='ID 0x42'):
            LinuxIMU(bus)
        assert not writes
        return
    sensor=LinuxIMU(bus)
    assert list(map(tuple,writes))==[(18,68),(16,64),(17,64)]
    acc,gyro=sensor.sample()
    assert acc[2]==pytest.approx(-9.80665,abs=.01)
    assert gyro==pytest.approx((math.radians(8.75),math.radians(-8.75),0))


def startup(samples):
    from types import SimpleNamespace
    reader=Reader([1,-2,-3])
    data=iter(samples)
    reader.done=SimpleNamespace(wait=lambda _: next(done))
    done=iter([False]*len(samples)+[True])
    reader.collect(SimpleNamespace(sample=lambda:next(data)))
    return reader


def test_startup_preserves_real_tilt_and_recovers_after_motion():
    tilt=math.radians(12)
    acc=(0,-9.807*math.sin(tilt),-9.807*math.cos(tilt))
    still=(acc,(.01,0,0))
    moving=(acc,(.2,0,0))
    assert 'gyro' in startup([moving]).state
    assert '10/60' in startup([still]*59+[moving]+[still]*10).state
    r=startup([moving]+[still]*61)
    assert r.state=='ready'
    assert r.sample[1]==pytest.approx(tilt)
    assert r.sample[2]==pytest.approx(0.)


@pytest.mark.parametrize('acc,reason',[
    ((0,0,9.807),'Z axis'), ((0,0,0),'acceleration'), ((0,-5,-8.5),'reduce tilt')])
def test_startup_reports_blocker(acc,reason):
    r=startup([(acc,(0,0,0))]*100)
    assert reason in r.state and r.sample is None


def test_startup_rejects_vibration_then_recovers():
    vibrating=[((x,0,-9.807),(0,0,0)) for x in (.3,-.3)]*30
    assert 'vibration' in startup(vibrating).state
    assert startup(vibrating+[((0,0,-9.807),(0,0,0))]*61).state=='ready'


def test_recalibrate_and_settle_without_idle_feedback():
    from scripts.trot_replay import Replay
    from scripts.build_inverted import high_step_gaits
    replay = Replay(list(high_step_gaits())[1],1.)
    r = replay.runtime
    r.imu = Reader([1,-2,-3])
    r.config.update(imu_level=True,foot_lift_mm={'fl':2})
    def advance(i,roll):
        r.imu.sample=(i*.02,roll,0.)
        return replay(i*.02,r.hardware.positions.copy())
    for i in range(1,34):
        q=advance(i,.12)
    with pytest.raises(ValueError,match='Pause'):
        r.dispatch('imu_recalibrate',{})
    phase=r.phase_time
    r.dispatch('manual',{})
    for i in range(34,65):
        neutral=advance(i,-.12)
    assert r.phase_time==phase and r.settle_depth is None
    for leg in ('fl','fr','rl','rr'):
        def foot(p):
            return planar_fk(p[leg+'_hip'],p[leg+'_knee'])
        assert foot(neutral)==pytest.approx((foot(q)[0],-.284 if leg=='fl' else -.286))
    assert advance(65,.18)==neutral
    r.dispatch('imu_recalibrate',{})
    assert r.imu.sample is None and r.imu.reset_requested.is_set()
    assert r.config['imu_level'] and r.hardware.positions==neutral


def test_imu_read_error_reopens_bus(monkeypatch):
    from unittest.mock import Mock, mock_open
    from me193.robot import imu
    reader=Reader([1,-2,-3])
    reader.done=Mock()
    reader.done.is_set.side_effect=[False,False,True]
    reader.track_gravity(0,(0.,0.,9.8))
    reader.sample=(0.,0.,0.)
    monkeypatch.setattr(imu,'open',mock_open(),raising=False)
    monkeypatch.setattr(imu,'LinuxIMU',Mock())
    reader.collect=Mock(side_effect=[OSError('transient'),None])
    reader.run()
    assert reader.collect.call_count==2
    reader.done.wait.assert_called_once_with(2.)
    assert reader.sample is None and reader.gravity_sample is None


@pytest.mark.parametrize('field,bearing',[
    ((20,0,-40),0),((0,20,-40),90),((-20,0,-40),180),((0,-20,-40),270),
    ((20,-.01,-40),0),((0,0,40),None),((120,0,0),None)])
def test_compass_bearings(field,bearing):
    from me193.robot.imu import magnetic_heading
    assert magnetic_heading((0,0,9.8),field)==bearing


def test_compass_mount_tilt_and_expiry():
    reader=Reader([1,-2,-3])
    reader.track_gravity(1.,reader.transform((0,-5.88,-7.84)))
    # 20 uT left plus 40 uT down with a rolled chassis.
    reader.magnetic_sample=(1.,reader.transform((0,8,44)))
    assert reader.status(1.04)['heading_deg']==90
    assert 'heading_deg' not in reader.status(1.1)
    reader.track_gravity(1.3,(0,0,9.8))
    assert 'heading_deg' not in reader.status(1.31)


def test_lis3mdl_id_and_fresh_sample(monkeypatch):
    import sys,struct
    from unittest.mock import Mock
    from me193.robot.imu import LinuxMagnetometer
    monkeypatch.setitem(sys.modules,'fcntl',Mock())
    bus=Mock()
    bus.write.return_value=2
    read=Mock(side_effect=[bytes([0]),bytes([0x3d]),bytes([0]),bytes([8]),
                           struct.pack('<3h',3421,-3421,0)])
    monkeypatch.setattr(LinuxMagnetometer,'read',read)
    sensor=LinuxMagnetometer(bus)
    assert sensor.address==0x1e
    assert sensor.sample() is None
    assert sensor.sample()==(50.,-50.,0.)
    read.assert_called_with(0xa8,6)

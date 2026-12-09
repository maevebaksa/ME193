import json
import math
from pathlib import Path
import pytest
from scripts.build_passive_foot_crawl import build,foot_target,DUTY,OFFSETS,DOWN,LIFT
from me193.leg_coordinates import planar_fk,outward_sign
from me193.shared import sample_gait


def test_crawl_support_lift_and_consistent_stance_direction():
    gait=build()
    saved=Path(__file__).resolve().parents[1]/'gaits/forward120/passive-foot-crawl.json'
    assert json.loads(saved.read_text())==gait
    for i in range(1000):
        phase=i/1000
        assert sum((phase+offset)%1>DUTY for offset in OFFSETS.values())<=1
        q=sample_gait(gait,phase/gait['frequency_hz'])
        for leg,offset in OFFSETS.items():
            x,down=planar_fk(q[leg+'_hip'],q[leg+'_knee'])
            expected=foot_target(leg,phase)
            assert (x,down)==pytest.approx(expected,abs=.0005)
            assert DOWN-LIFT-.0005<=down<=DOWN+.0005
            assert 0<=q[leg+'_knee']<=math.radians(120)
        # During contact, all feet move backwards at the same body-relative rate.
        velocities=[]
        for leg,offset in OFFSETS.items():
            if (phase+offset)%1<DUTY-.00001:
                a=foot_target(leg,phase)[0];b=foot_target(leg,phase+.000001)[0]
                velocities.append(outward_sign(leg)*(b-a)/.000001)
        assert velocities==pytest.approx([-.05/DUTY]*len(velocities),abs=1e-8)
    assert gait['metadata']['max_target_joint_rate_rad_s']<=2.500000001


def test_transfer_waits_until_pin_is_lifted():
    for leg,offset in OFFSETS.items():
        for u in (.25,.4,.5,.6,.75):
            phase=(DUTY+(1-DUTY)*u-offset)%1
            assert foot_target(leg,phase)[1]==pytest.approx(DOWN-LIFT)


def test_runtime_follows_crawl_after_stand_entry():
    from me193.robot.runtime import RobotRuntime
    root=Path(__file__).resolve().parents[1]
    config=json.loads((root/'configs/robot-forward120.json').read_text())
    gait=build();clock=[0.]
    runtime=RobotRuntime(config,[gait],clock=lambda:clock[0])
    runtime.dispatch('arm',{});runtime.dispatch('home',{});runtime.tick()
    for i in range(1,252):
        clock[0]=i*.02;runtime.last_seen=clock[0];runtime.tick()
    assert not runtime.stand_in_progress
    runtime.dispatch('manual',{'forward':1.})
    # Two cycles at the saved 25% scale; first cycle includes stance entry.
    for i in range(math.ceil(2/gait['frequency_hz']/config['gait_speed_scale']/.02)):
        clock[0]+=.02;runtime.last_seen=clock[0];runtime.tick()
        if runtime.phase_time>1/gait['frequency_hz']:
            expected=sample_gait(gait,runtime.phase_time)
            for name,value in expected.items():
                if not name.startswith('arm_'):
                    assert runtime.hardware.positions[name]==pytest.approx(value,abs=1e-8)

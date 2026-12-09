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

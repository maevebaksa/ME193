import copy
import json
from pathlib import Path
import pytest
from me193.robot.runtime import RobotRuntime
from me193.shared import sample_gait

ROOT=Path(__file__).resolve().parents[1]


def make(scale):
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    config['gait_speed_scale']=scale
    gait=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    clock=[0.]
    runtime=RobotRuntime(config,[gait],clock=lambda:clock[0])
    runtime.dispatch('arm',{})
    return runtime,clock,gait


def test_quarter_speed_scales_cycle_and_transition_slew():
    runtime,clock,gait=make(.25)
    calls=[]
    runtime.hardware.move=lambda positions,duration_ms=50:calls.append(positions)
    runtime.dispatch('manual',{'forward':1})
    clock[0]=.02;runtime.tick()
    assert runtime.phase_time==pytest.approx(.005)
    assert max(abs(v) for v in calls[0].values())<=gait['metadata']['target_slew_rad_s']*.25*.02+1e-10


def test_script_cycles_take_four_times_longer_but_wait_is_unchanged():
    runtime,clock,gait=make(.25)
    runtime.dispatch('script',{'steps':[{'command':'forward','cycles':2}]})
    runtime.tick()
    assert runtime.step_remaining==pytest.approx(8/gait['frequency_hz'])
    runtime.dispatch('script',{'steps':[{'command':'wait','cycles':2}]})
    runtime.tick()
    assert runtime.step_remaining==2


def test_half_stick_slows_trajectory_instead_of_shrinking_leg_pose():
    runtime,clock,gait=make(.25)
    expected=sample_gait(gait,.0025,command='forward')
    runtime.hardware.positions.update(expected)
    runtime.dispatch('manual',{'forward':.5})
    clock[0]=.02;runtime.tick()
    assert runtime.phase_time==pytest.approx(.0025)
    assert runtime.hardware.positions==pytest.approx(expected)


def test_rate_telemetry_includes_stick_cap_and_tracking():
    runtime,clock,gait=make(.63)
    class Tracking:
        factor=.5
        fault=None
        def status(self,now):return {}
        def collect(self,now):pass
        def advance(self,dt,walking):pass
        def request(self,*args):pass
        def skip(self):pass
    runtime.tracking=Tracking()
    runtime.dispatch('manual',{'forward':.6})
    clock[0]=.02
    runtime.tick()
    assert runtime.telemetry()['gait_rate']==pytest.approx(.189)
    runtime.dispatch('manual',{'forward':0.})
    assert runtime.telemetry()['gait_rate']==0

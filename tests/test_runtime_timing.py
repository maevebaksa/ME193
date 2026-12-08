"""Robot scheduler and servo-duration contracts without physical hardware."""
import asyncio
import json
from pathlib import Path

import pytest

from me193.robot.runtime import RobotRuntime,run_control_loop

ROOT=Path(__file__).resolve().parents[1]


def run_fake_loop(io_durations,fault_at=None):
    now=[0.];starts=[];sleeps=[];stops=[]
    class Runtime:
        def tick(self):
            index=len(starts);starts.append(now[0]);now[0]+=io_durations[index]
            if index==fault_at:raise OSError('simulated bus failure')
        def stop(self,reason):stops.append(reason)
    async def sleep(delay):
        sleeps.append(delay);now[0]+=delay
        if len(starts)==len(io_durations):raise asyncio.CancelledError
    with pytest.raises(asyncio.CancelledError):
        asyncio.run(run_control_loop(Runtime(),clock=lambda:now[0],sleep=sleep))
    return starts,sleeps,stops


def test_six_millisecond_io_is_included_in_twenty_millisecond_period():
    starts,sleeps,stops=run_fake_loop([.006]*6)
    assert starts==pytest.approx([0,.02,.04,.06,.08,.1])
    assert sleeps==pytest.approx([.014]*6) and not stops


def test_overruns_skip_missed_slots_without_catchup_bursts():
    starts,sleeps,stops=run_fake_loop([.045,.006,.065,.006])
    assert starts==pytest.approx([0,.06,.08,.16])
    assert sleeps==pytest.approx([.015,.014,.015,.014]) and not stops
    assert all(b-a>=.02-1e-12 for a,b in zip(starts,starts[1:]))


def test_loop_fault_stops_runtime_and_retains_deadline_schedule(capsys):
    starts,_,stops=run_fake_loop([.006,.006,.006],fault_at=0)
    assert stops==['hardware_fault'] and starts==pytest.approx([0,.02,.04])
    assert 'simulated bus failure' in capsys.readouterr().out


def test_bus_fault_disarms_real_runtime_and_prevents_subsequent_motion(monkeypatch):
    config=json.loads((ROOT/'configs/robot.json').read_text(encoding='utf-8'))
    gait=json.loads((ROOT/'gaits/demo-trot.json').read_text(encoding='utf-8'))
    now=[0.];runtime=RobotRuntime(config,[gait],clock=lambda:now[0]);runtime.dispatch('arm',{})
    runtime.dispatch('pump',{'enabled':True});runtime.dispatch('manual',{'forward':1})
    attempts=[];sleeps=[]
    def fail_move(*args,**kwargs):attempts.append(now[0]);raise OSError('fake disconnected bus')
    monkeypatch.setattr(runtime.hardware,'move',fail_move)
    async def sleep(delay):
        sleeps.append(delay);now[0]+=delay
        if len(sleeps)==4:raise asyncio.CancelledError
    with pytest.raises(asyncio.CancelledError):
        asyncio.run(run_control_loop(runtime,clock=lambda:now[0],sleep=sleep))
    assert len(attempts)==1 and not runtime.armed and runtime.state=='hardware_fault'
    assert not any(runtime.hardware.outputs.values()) and not any(runtime.manual.values())


@pytest.mark.parametrize('period',[0,-.02,float('nan'),float('inf')])
def test_invalid_control_period_rejected(period):
    with pytest.raises(ValueError,match='positive and finite'):
        asyncio.run(run_control_loop(object(),period_s=period))


@pytest.mark.parametrize('elapsed,expected_ms',[(0,1),(.006,6),(.02,20),(.05,50),(.12,100)])
def test_live_leg_and_manual_arm_servo_duration_matches_clamped_elapsed_tick(monkeypatch,elapsed,expected_ms):
    config=json.loads((ROOT/'configs/robot.json').read_text(encoding='utf-8'))
    gait=json.loads((ROOT/'gaits/demo-trot.json').read_text(encoding='utf-8'))
    now=[0.];runtime=RobotRuntime(config,[gait],clock=lambda:now[0]);runtime.dispatch('arm',{})
    calls=[];move=runtime.hardware.move
    def capture(positions,duration_ms=50):
        calls.append((dict(positions),duration_ms));move(positions,duration_ms)
    monkeypatch.setattr(runtime.hardware,'move',capture)
    runtime.dispatch('manual',{'forward':1,'arm_x':1,'arm_y':-1});now[0]=elapsed;runtime.tick()
    assert len(calls)==2 and all(duration==expected_ms for _,duration in calls)
    assert set(calls[1][0])==set(config['arm_joints'])
    runtime.dispatch('script',{'steps':[{'command':'pose','positions':{'arm_l':.1},'duration_s':3}]})
    calls.clear();now[0]+=.02;runtime.tick()
    assert calls==[({'arm_l':.1},3000)]

import json
from pathlib import Path

import pytest

from me193.robot.runtime import RobotRuntime
from me193.shared import validate_gait

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('choice',['four-leg-fast','four-leg-speed'])
@pytest.mark.parametrize('direction',[-1,1])
def test_failed_turn_is_rejected_and_previous_motion_is_held(choice,direction,monkeypatch):
    config=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text())
    gait=json.loads((ROOT/f'gaits/cad-clearance/{choice}.json').read_text())
    clock=[0.];runtime=RobotRuntime(config,[gait],clock=lambda:clock[0]);calls=[]
    monkeypatch.setattr(runtime.hardware,'move',lambda positions,duration_ms=50:calls.append(dict(positions)))
    runtime.dispatch('arm',{});runtime.dispatch('manual',{'forward':1})
    clock[0]=.02;runtime.tick();assert calls
    count=len(calls)
    with pytest.raises(ValueError,match='Turning is disabled'):
        runtime.dispatch('manual',{'forward':1,'turn':direction})
    assert runtime.armed and runtime.state=='turn_blocked'
    assert not any(runtime.manual.values()) and not runtime.steps and runtime.step_command is None
    clock[0]=.04;runtime.tick();assert len(calls)==count


@pytest.mark.parametrize('direction',['left','right'])
def test_script_with_failed_turn_is_rejected_before_start(direction):
    config=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text())
    gait=json.loads((ROOT/'gaits/cad-clearance/four-leg-fast.json').read_text())
    runtime=RobotRuntime(config,[gait]);runtime.dispatch('arm',{})
    with pytest.raises(ValueError,match='Turning is disabled'):
        runtime.dispatch('script',{'steps':[{'command':'forward','cycles':2},{'command':direction,'cycles':1}]})
    assert runtime.steps==[] and runtime.step_command is None


def test_legacy_gait_without_restriction_keeps_existing_turn_commands():
    config=json.loads((ROOT/'configs/robot.json').read_text())
    gait=json.loads((ROOT/'gaits/demo-trot.json').read_text())
    runtime=RobotRuntime(config,[gait]);runtime.dispatch('arm',{})
    runtime.dispatch('manual',{'turn':1})
    assert runtime.manual['turn']==1


@pytest.mark.parametrize('bad',[0,1,'false'])
def test_turn_permission_cannot_be_a_truthy_non_boolean(bad):
    gait=json.loads((ROOT/'gaits/demo-trot.json').read_text())
    gait.setdefault('metadata',{})['allow_turning']=bad
    with pytest.raises(ValueError,match='allow_turning must be boolean'):validate_gait(gait)

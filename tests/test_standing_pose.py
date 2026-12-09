import copy
import json
import math
from pathlib import Path
import pytest
from me193.robot.runtime import RobotRuntime
from me193.robot.standing import standing_pose

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('command',['home','startup'])
@pytest.mark.parametrize('choice',['four-leg-fast','four-leg-speed'])
def test_hardware_stand_is_same_for_all_legs_and_independent_of_gait(command,choice,monkeypatch):
    config=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text())
    for joint in config['joints'].values():
        if joint['id'] in (11,12,21,42,51,52):joint['direction']=-1
    config['joints']['fl_hip']['zero_deg']=121.5
    before=copy.deepcopy(config)
    gait=json.loads((ROOT/f'gaits/cad-clearance/{choice}.json').read_text())
    runtime=RobotRuntime(config,[gait],clock=lambda:0.)
    calls=[]
    monkeypatch.setattr(runtime.hardware,'move',lambda positions,duration_ms:calls.append((positions,duration_ms)))
    runtime.dispatch('arm',{})
    runtime.dispatch(command,{})
    assert not calls
    runtime.tick()
    positions,duration=calls[0]
    for leg in ('fl','fr','rl','rr'):
        assert positions[leg+'_hip']==math.radians(-25)
        assert positions[leg+'_knee']==math.radians(20)
    assert positions['arm_l']==positions['arm_r']==0
    assert duration==5000 and len(positions)==10
    assert config==before


def test_stand_does_not_expand_limits_to_force_pose():
    config=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text())
    config['joints']['fl_hip']['min_rad']=-.1
    with pytest.raises(ValueError,match='fl_hip'):standing_pose(config)

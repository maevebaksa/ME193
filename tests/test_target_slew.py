"""Verified gait slew is portable data bounded by the robot's local ceiling."""
import copy
import json
from pathlib import Path
import pytest

from me193.shared import validate_gait
from me193.robot.runtime import RobotRuntime
from me193.sim.quadruped import make_quadruped_gait

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture
def definitions():
    profile=json.loads((ROOT/'models/cad_bracket/profile.json').read_text())
    gait=make_quadruped_gait(profile)
    config=json.loads((ROOT/'configs/robot-cad-passive.json').read_text())
    config['model_id']=profile['model_id'];config['default_gait']=gait['id'];config['gait_slew_rad_s']=2.
    return config,gait


@pytest.mark.parametrize('value',[float('nan'),float('inf'),True,False,-1.,0.,.049,5.001,'1',None])
def test_invalid_declared_slew_rejected(definitions,value):
    _,gait=definitions;gait['metadata']['target_slew_rad_s']=value
    with pytest.raises(ValueError):validate_gait(gait)


def test_over_ceiling_gait_rejected_on_service_start_and_upload(definitions,tmp_path):
    config,gait=definitions;config['gait_slew_rad_s']=1.;gait['metadata']['target_slew_rad_s']=1.5
    with pytest.raises(ValueError,match='higher target slew'):RobotRuntime(config,[gait])
    runtime=RobotRuntime(config,[],gait_dir=tmp_path)
    before=copy.deepcopy(runtime.gaits)
    with pytest.raises(ValueError,match='higher target slew'):runtime.dispatch('gait_upload',{'gait':gait})
    assert runtime.gaits==before and not list(tmp_path.iterdir())


def test_declared_rate_is_rejected_for_unslewed_sinusoidal_representation(definitions):
    _,gait=definitions;gait.pop('trajectory');gait['metadata']['target_slew_rad_s']=1.
    with pytest.raises(ValueError):validate_gait(gait)


@pytest.mark.parametrize('declared,expected_rate',[(.5,.5),(1.,1.),(1.5,1.5),(2.,2.),(None,2.)])
def test_actual_per_step_slew_uses_declared_rate_or_legacy_local_rate(definitions,declared,expected_rate):
    config,gait=definitions
    if declared is not None:gait['metadata']['target_slew_rad_s']=declared
    now=[0.];runtime=RobotRuntime(config,[gait],clock=lambda:now[0]);runtime.dispatch('arm',{});runtime.dispatch('manual',{'forward':1})
    previous=dict(runtime.hardware.positions);largest_step=0.
    for _ in range(40):
        now[0]+=.02;runtime.last_seen=now[0];runtime.tick();positions=dict(runtime.hardware.positions)
        step=max(abs(positions[n]-previous[n]) for n in positions)
        assert step<=expected_rate*.02+1e-10
        largest_step=max(largest_step,step);previous=positions
    assert largest_step==pytest.approx(expected_rate*.02)
    assert runtime.hardware.positions['arm_l']==0 and runtime.hardware.positions['arm_r']==0


def test_higher_local_ceiling_does_not_silently_speed_up_lower_rate_gait(definitions):
    config,gait=definitions;gait['metadata']['target_slew_rad_s']=.7
    traces=[]
    for ceiling in (.7,2.,5.):
        local=copy.deepcopy(config);local['gait_slew_rad_s']=ceiling;now=[0.]
        runtime=RobotRuntime(local,[gait],clock=lambda:now[0]);runtime.dispatch('arm',{});runtime.dispatch('manual',{'forward':1})
        trace=[]
        for _ in range(100):
            now[0]+=.02;runtime.last_seen=now[0];runtime.tick();trace.append(dict(runtime.hardware.positions))
        traces.append(trace)
    assert traces[0]==traces[1]==traces[2]

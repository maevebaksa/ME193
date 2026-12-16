import copy
import json
from unittest.mock import Mock
import pytest
from me193.robot.runtime import RobotRuntime


def robot(tmp_path):
    config={'model_id':'test','gait_speed_scale':.25,'joints':{'hip':{
        'id':1,'zero_deg':120,'direction':1,'min_rad':-1,'max_rad':1}}}
    gait=dict(schema_version=1,id='test',name='test',model_id='test',frequency_hz=.5,
              joints={'hip':dict(offset_rad=0.,amplitude_rad=.2,phase_rad=0.)})
    r=RobotRuntime(config,[gait],clock=lambda:0.,config_path=tmp_path/'robot.json')
    r.dispatch('arm',{})
    return r


def test_speed_persists_without_motion_or_disarming(tmp_path):
    r=robot(tmp_path);r.phase_time=1.3
    r.hardware.move=Mock();r.hardware.stop=Mock()
    r.dispatch('gait_speed',{'scale':1.})
    assert r.armed and r.phase_time==1.3
    assert r.telemetry()['gait_speed_scale']==1.
    assert json.loads(r.config_path.read_text())['gait_speed_scale']==1.
    r.hardware.move.assert_not_called();r.hardware.stop.assert_not_called()


@pytest.mark.parametrize('scale',[True,0,1.1,float('nan'),float('inf')])
def test_invalid_speed_keeps_previous_value(tmp_path,scale):
    r=robot(tmp_path)
    with pytest.raises(ValueError):r.dispatch('gait_speed',{'scale':scale})
    assert r.gait_speed_scale==.25 and r.armed


@pytest.mark.parametrize('activity',['manual','script','stand'])
def test_speed_requires_pause_not_disarm(tmp_path,activity):
    r=robot(tmp_path)
    if activity=='manual':r.manual['forward']=1
    elif activity=='script':r.steps=[{'command':'forward','cycles':1}]
    else:r.stand_in_progress=True
    with pytest.raises(ValueError,match='Pause motion'):r.dispatch('gait_speed',{'scale':1.})
    assert r.armed and r.gait_speed_scale==.25


def test_disk_failure_is_atomic(tmp_path,monkeypatch):
    r=robot(tmp_path);before=copy.deepcopy(r.config)
    monkeypatch.setattr(r,'save_config',Mock(side_effect=OSError('disk full')))
    with pytest.raises(ValueError,match='Could not save speed'):r.dispatch('gait_speed',{'scale':1.})
    assert r.config==before and r.armed and r.gait_speed_scale==.25


def test_full_speed_advances_phase_four_times_faster(tmp_path):
    r=robot(tmp_path);now=[0.];r.clock=lambda:now[0]
    r.dispatch('manual',{'forward':1.})
    now[0]=.02;r.tick();slow=r.phase_time
    r.dispatch('manual',{'forward':0.});r.dispatch('gait_speed',{'scale':1.})
    r.dispatch('manual',{'forward':1.})
    before=r.phase_time;now[0]=.04;r.tick()
    assert r.phase_time-before==pytest.approx(4*slow)


def test_independent_walk_and_turn_speed(tmp_path):
    r=robot(tmp_path)
    assert r.telemetry()['turn_speed_scale']==.25
    r.dispatch('gait_speed',dict(scale=.5,turn_scale=.75))
    saved=json.loads(r.config_path.read_text())
    assert (saved['gait_speed_scale'],saved['turn_speed_scale'])==(.5,.75)
    restarted=RobotRuntime(saved,list(r.gaits.values()))
    assert restarted.telemetry()['turn_speed_scale']==.75
    with pytest.raises(ValueError):
        r.dispatch('gait_speed',dict(scale=1.,turn_scale=1.25))
    assert (r.gait_speed_scale,r.turn_speed_scale)==(.5,.75)
    assert json.loads(r.config_path.read_text())==saved
    r.dispatch('gait_speed',dict(scale=.25))
    assert r.turn_speed_scale==.25

"""Gait changes hold the commanded pose without dropping an armed robot."""
import copy
from pathlib import Path
from unittest.mock import Mock

import pytest

from me193.robot.runtime import RobotRuntime


@pytest.fixture
def runtime(tmp_path):
    config = {'model_id': 'test', 'joints': {'hip': {
        'id': 1, 'zero_deg': 120, 'direction': 1, 'min_rad': -1, 'max_rad': 1}}}
    gait = dict(schema_version=1, id='first', name='First', model_id='test',
                frequency_hz=.5, joints={'hip': dict(offset_rad=0., amplitude_rad=.2, phase_rad=0.)})
    second = dict(copy.deepcopy(gait), id='second')
    robot = RobotRuntime(config, [gait, second], clock=lambda: 0., gait_dir=tmp_path)
    robot.dispatch('arm', {})
    robot.manual.update(forward=.8, arm_x=.2)
    robot.steps = [{'command': 'forward', 'cycles': 2}]
    robot.step_command = 'forward'
    robot.step_remaining = 3.
    robot.phase_time = 2.
    robot.hardware.positions['hip'] = .15
    robot.hardware.stop = Mock(side_effect=AssertionError('Torque must remain enabled'))
    robot.hardware.move = Mock(side_effect=AssertionError('Switch must not command motion'))
    return robot


@pytest.mark.parametrize('operation', ['select', 'replace'])
def test_armed_switch_holds_pose_cancels_playback_and_accepts_fresh_manual(runtime, operation):
    before = dict(runtime.hardware.positions)
    if operation == 'select':
        runtime.dispatch('gait_select', {'id': 'second'})
    else:
        gait = dict(copy.deepcopy(runtime.gaits['first']), frequency_hz=.8)
        runtime.dispatch('gait_upload', {'gait': gait})
        assert runtime.gaits['first']['frequency_hz'] == .8
    assert runtime.armed and runtime.state == 'armed'
    assert not runtime.steps and runtime.step_command is None
    assert runtime.step_remaining == runtime.phase_time == 0
    assert not any(runtime.manual.values())
    runtime.tick()
    assert runtime.hardware.positions == before
    runtime.hardware.stop.assert_not_called()
    runtime.hardware.move.assert_not_called()
    runtime.dispatch('manual', {'forward': .3})
    assert runtime.manual['forward'] == .3


def test_inactive_upload_does_not_interrupt_playback(runtime):
    gait = dict(copy.deepcopy(runtime.gaits['second']), frequency_hz=.8)
    runtime.dispatch('gait_upload', {'gait': gait})
    assert runtime.gait_id == 'first' and runtime.armed
    assert runtime.phase_time == 2. and runtime.step_command == 'forward'
    assert runtime.manual['forward'] == .8 and runtime.steps
    assert len(list(runtime.gait_dir.glob('*.json'))) == 1


@pytest.mark.parametrize('failure', ['invalid', 'unknown', 'stand', 'disk'])
def test_rejected_change_is_atomic(runtime, monkeypatch, failure):
    gait = copy.deepcopy(runtime.gaits['first'])
    kind, payload = 'gait_upload', {'gait': gait}
    if failure == 'invalid':
        gait['joints']['hip']['amplitude_rad'] = 2.
    elif failure == 'unknown':
        kind, payload = 'gait_select', {'id': 'missing'}
    elif failure == 'stand':
        runtime.stand_in_progress = True
    elif failure == 'disk':
        monkeypatch.setattr(Path, 'replace', Mock(side_effect=OSError('disk full')))
    before = copy.deepcopy((runtime.gaits, runtime.gait_id, runtime.steps, runtime.manual,
                            runtime.step_command, runtime.phase_time, runtime.hardware.positions))
    with pytest.raises(ValueError):
        runtime.dispatch(kind, payload)
    assert before == (runtime.gaits, runtime.gait_id, runtime.steps, runtime.manual,
                      runtime.step_command, runtime.phase_time, runtime.hardware.positions)
    assert runtime.armed
    runtime.hardware.stop.assert_not_called()
    runtime.hardware.move.assert_not_called()


def test_setup_still_requires_disarmed_service(runtime):
    runtime.setup = True
    with pytest.raises(ValueError, match='disarmed'):
        runtime.dispatch('setup_scan', {})
    with pytest.raises(ValueError, match='--setup'):
        runtime.dispatch('arm', {})


def test_switch_ack_stale_manual_and_duplicate_selection_do_not_resume(runtime):
    runtime.owner = 'deck'
    def send(seq, kind, payload):
        return runtime.receive(dict(version=1, id=str(seq), seq=seq, type=kind,
                                    payload=payload, token=''), ('deck', 1234))
    assert send(10, 'gait_select', {'id': 'second'})['ok']
    assert not send(9, 'manual', {'forward': 1})['ok']
    assert not any(runtime.manual.values())
    assert send(11, 'manual', {'forward': .3})['ok']
    assert send(10, 'gait_select', {'id': 'second'})['ok']  # cached acknowledgement
    assert runtime.manual['forward'] == .3


def test_failed_persistence_reply_does_not_disarm(runtime, monkeypatch):
    runtime.owner = 'deck'
    monkeypatch.setattr(Path, 'replace', Mock(side_effect=OSError('disk full')))
    reply = runtime.receive(dict(version=1, id='save', seq=1, type='gait_upload',
                                 payload={'gait': runtime.gaits['first']}, token=''), ('deck', 1234))
    assert not reply['ok'] and 'Could not save gait' in reply['error']
    assert runtime.armed and runtime.step_command == 'forward'
    runtime.hardware.stop.assert_not_called()

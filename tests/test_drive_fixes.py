"""Drive UI guards and Deck shoulder labels without hardware."""
import copy
from types import SimpleNamespace
import pytest
from test_native_controller import app,window
from PySide6.QtWidgets import QPushButton


@pytest.mark.parametrize('allowed',[False,True])
def test_manual_uses_telemetry_active_gait_and_preserves_other_axes(window,allowed):
    widget,backend=window
    active=copy.deepcopy(widget.gaits[0]);active['id']='actual-active'
    active.setdefault('metadata',{})['allow_turning']=allowed
    widget.gaits.append(active);widget.telemetry={'gait':active['id']}
    payload={'forward':.7,'turn':-.6,'arm_x':.4,'arm_y':-.2}
    widget.send('manual',payload)
    assert backend.calls[-1]==('manual',dict(payload,turn=-.6 if allowed else 0.))
    assert payload['turn']==-.6


def test_l1_label_retains_left_shoulder_gamepad_mapping(window):
    widget,backend=window
    assert 'L1' in widget.hold_button.text() and 'LB' not in widget.hold_button.text()
    assert 'L1' in widget.input_hint.text()
    widget.preview=False;widget.active=True;widget.page=0;widget.inhibit=False;widget.last_drive=0
    widget.gamepad=SimpleNamespace(poll=lambda:((.3,-.7,.4,-.5),{'lb'},True))
    widget.tick()
    assert backend.calls[-1]==('manual',{'forward':.7,'turn':.3,'arm_x':.4,'arm_y':.5})
    widget.gamepad=SimpleNamespace(poll=lambda:((0,0,0,0),set(),True))
    widget.tick()
    assert backend.calls[-1]==('manual',{'forward':0,'turn':0,'arm_x':0,'arm_y':0})
    widget.preview=True


def test_home_and_stand_buttons_send_real_robot_commands(window):
    widget,backend=window
    for label,command in [('Trot Stand','trot_stand'),('Basic Stand','startup')]:
        buttons=[b for b in widget.findChildren(QPushButton) if b.text()==label]
        assert len(buttons)==1
        buttons[0].click()
        assert backend.calls[-1]==(command,{})


def test_forward120_diagnostics_uses_full_servo_degrees(window):
    import json,math
    from pathlib import Path
    from PySide6.QtWidgets import QCheckBox,QDoubleSpinBox
    widget,backend=window
    root=Path(__file__).resolve().parents[1]
    widget.config=json.loads((root/'configs/robot-forward120.json').read_text())
    widget.diagnostics_dialog();panel=widget.overlays[-1]
    panel.findChildren(QCheckBox)[0].setChecked(True)
    values=panel.findChildren(QDoubleSpinBox)
    sends=[b for b in panel.findChildren(QPushButton) if b.text()=='Send']
    assert len(values)==10
    assert all(v.minimum()==0 and v.maximum()==240 for v in values)
    joint=next(iter(widget.config['joints']));spec=widget.config['joints'][joint]
    for target in (0,240):
        values[0].setValue(target);sends[0].click()
        command,payload=backend.calls[-1]
        assert command=='servo'
        physical=spec['zero_deg']+spec['direction']*math.degrees(payload['position_rad'])
        assert physical==pytest.approx(target)


def test_y_releases_and_a_activates_focused_control(window):
    widget,backend=window
    widget.preview=False;widget.active=True;widget.page=0
    widget.gamepad=SimpleNamespace(poll=lambda:((0,0,0,0),{'y'},True))
    widget.tick()
    assert backend.calls[-1]==('grip',{'closed':False})
    widget.on_completed('grip',{})
    backend.calls.clear();widget.previous=set()
    selected=[]
    focus=QPushButton('Menu action',widget);focus.clicked.connect(lambda:selected.append(True));focus.show();focus.setFocus()
    from PySide6.QtWidgets import QApplication
    QApplication.processEvents()
    widget.gamepad=SimpleNamespace(poll=lambda:((0,0,0,0),{'a'},True))
    widget.tick()
    assert selected==[True]
    assert not any(kind=='grip' for kind,payload in backend.calls)
    widget.preview=True


def test_gait_switch_pauses_then_uploads_selects_and_requires_l1_release(window):
    widget,backend=window
    widget.preview=False;widget.active=True;widget.page=0;widget.inhibit=False
    widget.gamepad=SimpleNamespace(poll=lambda:((0,-1,0,0),{'lb'},True))
    widget.on_telemetry({'gait':'previous','armed':True})
    widget.gait_choice.setCurrentIndex(0)
    requested=widget.pending_gait
    assert backend.calls[-1]==('manual',dict(forward=0,turn=0,arm_x=0,arm_y=0))
    assert not any(kind=='gait_upload' for kind,_ in backend.calls)
    widget.tick()
    widget.on_completed('stop_motion',{})
    assert backend.calls[-1][0]=='gait_upload'
    widget.on_completed('gait_upload',{})
    assert widget.pending_gait==requested
    assert backend.calls[-1]==('gait_select',{'id':requested})
    assert widget.telemetry['gait']=='previous'
    count=len(backend.calls);widget.tick();assert len(backend.calls)==count
    widget.on_completed('gait_select',{'telemetry':{'gait':requested,'armed':True}})
    assert widget.pending_gait is None and widget.telemetry['armed']
    assert widget.gait_choice.currentData()==requested
    widget.tick();assert len(backend.calls)==count
    widget.gamepad=SimpleNamespace(poll=lambda:((0,0,0,0),set(),True));widget.tick()
    widget.gamepad=SimpleNamespace(poll=lambda:((0,-1,0,0),{'lb'},True));widget.last_drive=0;widget.tick()
    assert backend.calls[-1][0]=='manual' and backend.calls[-1][1]['forward']==1
    assert not any(kind=='disarm' for kind,_ in backend.calls)
    widget.preview=True


@pytest.mark.parametrize('failure',['gait_upload','gait_select','stop_motion'])
def test_gait_switch_failure_unblocks_selector_but_holds_motion(window,failure):
    widget,backend=window
    widget.select_gait();widget.on_failed(failure,'specific failure')
    assert widget.pending_gait is None
    assert widget.gait_choice.isEnabled()
    assert widget.inhibit and not widget.held
    assert widget.notice.text()=='specific failure'


def test_gait_selection_must_be_confirmed_by_robot(window):
    widget,backend=window
    widget.select_gait();widget.on_completed('stop_motion',{})
    widget.on_completed('gait_upload',{})
    widget.on_completed('gait_select',{'telemetry':{'gait':'different'}})
    assert widget.pending_gait is None and widget.inhibit
    assert 'did not confirm' in widget.notice.text()


@pytest.mark.parametrize('scale',[.25,.5,.75,1.])
def test_speed_change_waits_for_stop_and_robot_confirmation(window,scale):
    widget,backend=window
    widget.on_telemetry({'gait_speed_scale':.25,'armed':True})
    widget.speed_choice.setCurrentIndex(widget.speed_choice.findData(scale))
    widget.apply_speed()
    assert backend.calls[-1]==('manual',dict(forward=0,turn=0,arm_x=0,arm_y=0))
    count=len(backend.calls);widget.select_gait();widget.apply_speed()
    assert len(backend.calls)==count
    widget.on_completed('stop_motion',{})
    assert backend.calls[-1]==('gait_speed',{'scale':scale})
    assert widget.speed_label.text()=='Speed: 25%'
    assert widget.send('manual',{'forward':1}) is False
    widget.on_completed('gait_speed',{'telemetry':{'gait_speed_scale':scale,'armed':True}})
    assert widget.speed_label.text()==f'Speed: {scale*100:g}%'
    assert not widget.motion_change_pending() and widget.inhibit
    assert widget.telemetry['armed']
    assert not any(kind=='disarm' for kind,_ in backend.calls)


def test_speed_change_rejected_or_unconfirmed_keeps_actual_value(window):
    widget,backend=window
    widget.on_telemetry({'gait_speed_scale':.25})
    widget.speed_choice.setCurrentIndex(widget.speed_choice.findData(1.))
    widget.apply_speed();widget.on_completed('stop_motion',{})
    widget.on_completed('gait_speed',{'telemetry':{'gait_speed_scale':.25}})
    assert 'did not confirm' in widget.notice.text()
    assert widget.speed_label.text()=='Speed: 25%'
    assert not widget.motion_change_pending() and widget.inhibit
    assert widget.gait_choice.isEnabled() and widget.apply_speed_button.isEnabled()


def test_gait_switch_blocks_speed_change(window):
    widget,backend=window
    widget.select_gait();count=len(backend.calls);widget.apply_speed()
    assert len(backend.calls)==count and widget.pending_speed is None

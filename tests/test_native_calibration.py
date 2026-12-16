"""Steam Deck joint calibration controls and telemetry."""
import copy
import math
from test_native_controller import app, window, find_button


def state(widget,released=False,armed=False,saved=False):
    assignments=copy.deepcopy(widget.config['joints'])
    return {'armed':armed,'setup':{'assignments':assignments},
            'calibration':{'released':released,'saved_all':saved}}


def test_dialog_has_explicit_calibration_actions_and_opens_without_motion(window):
    from PySide6.QtWidgets import QPushButton,QCheckBox
    widget,backend=window;widget.calibration_dialog()
    labels=[b.text() for b in widget.calibration_panel.findChildren(QPushButton)]
    assert 'Release all motors' in labels and 'Save all straight positions' in labels
    assert {'Show offsets','Reset leg offsets to 0°','Move all 10 servos to 120°'} <= set(labels)
    assert not any('Jog' in label or 'Read' in label for label in labels)
    assert not widget.calibration_reset_button.isEnabled()
    assert not widget.calibration_move_button.isEnabled()
    assert not widget.calibration_panel.findChildren(QCheckBox)
    assert not widget.calibration_capture_button.isEnabled()
    assert all(kind=='manual' and not any(payload.values()) for kind,payload in backend.calls)


def test_release_is_explicit_and_save_waits_for_ack(window):
    widget,backend=window;widget.calibration_dialog()
    widget.on_telemetry(state(widget,armed=True));widget.held=True
    widget.calibration_release()
    assert backend.calls[-1]==('servo_calibration_release',{})
    assert not widget.held and widget.inhibit
    assert not widget.calibration_capture_button.isEnabled()
    widget.on_completed('servo_calibration_release',{'telemetry':state(widget,released=True)})
    assert widget.calibration_capture_button.isEnabled()
    assert 'Straighten all ten' in widget.calibration_feedback.text()


def test_save_requests_all_ten_expected_centers_without_read_or_movement(window):
    widget,backend=window;widget.calibration_dialog()
    telemetry=state(widget,released=True)
    telemetry['setup']['assignments']['fl_hip']['zero_deg']=121.5
    widget.on_telemetry(telemetry);widget.calibration_capture()
    assert backend.calls[-1]==('servo_calibration_capture_all',{'expected_zero_deg':{
        name:joint['zero_deg'] for name,joint in telemetry['setup']['assignments'].items()}})
    assert len(backend.calls[-1][1]['expected_zero_deg'])==10
    assert not widget.calibration_capture_button.isEnabled()
    assert all(kind not in ('arm','servo_calibration_move','servo_calibration_read') for kind,payload in backend.calls)
    widget.on_completed('servo_calibration_capture_all',{'telemetry':state(widget,released=True,saved=True)})
    assert 'All 10 straight positions saved' in widget.calibration_feedback.text()


def test_release_cancels_pending_gait_or_speed_change(window):
    widget,backend=window;widget.calibration_dialog()
    widget.pending_gait='candidate';widget.pending_speed=.5
    widget.calibration_release()
    assert not widget.motion_change_pending()
    assert backend.calls[-1]==('servo_calibration_release',{})


def test_save_requires_released_disarmed_state_and_failure_can_retry(window):
    widget,backend=window;widget.calibration_dialog()
    for released,armed in [(False,False),(False,True),(True,True)]:
        widget.on_telemetry(state(widget,released,armed))
        before=len(backend.calls);widget.calibration_capture();assert len(backend.calls)==before
    widget.on_telemetry(state(widget,True,False));widget.calibration_capture()
    widget.on_failed('servo_calibration_capture_all','Servo read failed; nothing saved')
    assert widget.calibration_capture_button.isEnabled()
    assert 'nothing saved' in widget.notice.text()


def test_diagnostics_reads_updated_zero_without_reopening(window):
    import json
    from pathlib import Path
    from PySide6.QtWidgets import QCheckBox,QDoubleSpinBox,QPushButton
    widget,backend=window
    widget.config=json.loads((Path(__file__).resolve().parents[1]/'configs/robot-forward120.json').read_text())
    widget.diagnostics_dialog();panel=widget.overlays[-1]
    panel.findChildren(QCheckBox)[0].setChecked(True)
    assignments=copy.deepcopy(widget.config['joints'])
    assignments['fl_hip']['zero_deg']=125
    assignments['fl_hip']['min_rad']=math.radians(-125)
    assignments['fl_hip']['max_rad']=math.radians(115)
    widget.on_telemetry({'setup':{'assignments':assignments}})
    panel.findChildren(QDoubleSpinBox)[0].setValue(120)
    [b for b in panel.findChildren(QPushButton) if b.text()=='Send'][0].click()
    assert abs(backend.calls[-1][1]['position_rad']-math.radians(-5)/assignments['fl_hip']['direction'])<1e-9


def test_trim_panel_and_lift_list(window):
    from PySide6.QtWidgets import QPushButton
    widget,backend=window
    widget.config['model_id']='me193-hardware-outward120-v2'
    widget.reload_gaits()
    assert 'stationary-lift-fr' not in [g['id'] for g in widget.gaits]
    widget.on_telemetry({'foot_lift_mm':{'fr':.5}})
    widget.trim_dialog()
    buttons=widget.overlays[-1].findChildren(QPushButton)
    [b for b in buttons if b.text()=='+0.5'][1].click()
    next(b for b in buttons if b.text()=='Save foot trims').click()
    assert backend.calls[-1]==('foot_lift_mm',dict(fl=0,fr=1,rl=0,rr=0))


def test_offsets_are_read_only_signed_and_follow_pi_telemetry(window):
    widget,backend=window
    telemetry=state(widget,armed=True)
    joints=telemetry['setup']['assignments']
    joints['fl_hip'].update(id=11,zero_deg=123.12,direction=-1)
    joints['arm_r']['zero_deg']=117.5
    widget.on_telemetry(telemetry);widget.calibration_dialog()
    before=list(backend.calls)
    find_button(widget.calibration_panel,'Show offsets').click()
    assert len(widget.offset_rows)==10
    assert [cell.text() for cell in widget.offset_rows['fl_hip']]==['11','123.12°','+3.12°']
    assert widget.offset_rows['arm_r'][2].text()=='-2.50°'
    assert widget.offset_rows['fl_hip'][2].isVisible()
    joints['fl_hip']['zero_deg']=120
    widget.on_telemetry(telemetry)
    assert widget.offset_rows['fl_hip'][2].text()=='+0.00°'
    widget.on_connected(False)
    assert all(cell.text()=='—' for cells in widget.offset_rows.values() for cell in cells)
    find_button(widget.calibration_panel,'Back to calibration').click()
    assert not widget.offset_rows['fl_hip'][2].isVisible()
    assert backend.calls==before


def test_leg_reset_requires_confirmation_and_uses_disarmed_snapshot(window):
    widget,backend=window;widget.calibration_dialog()
    widget.on_telemetry(state(widget,armed=True))
    assert not widget.calibration_reset_button.isEnabled()
    telemetry=state(widget)
    joints=telemetry['setup']['assignments']
    joints['fl_hip']['zero_deg']=123
    widget.on_telemetry(telemetry)
    before=list(backend.calls)
    widget.calibration_reset_button.click()
    find_button(widget.overlays[-1],'Cancel').click()
    assert backend.calls==before
    widget.calibration_reset_button.click()
    joints['fl_hip']['zero_deg']=121
    widget.on_telemetry(telemetry)
    find_button(widget.overlays[-1],'Confirm reset').click()
    expected={name:j['zero_deg'] for name,j in joints.items() if not name.startswith('arm_')}
    expected['fl_hip']=123
    assert backend.calls[len(before):]==[('servo_calibration_reset_legs',{'expected_zero_deg':expected})]
    assert not widget.calibration_reset_button.isEnabled()
    widget.on_failed('servo_calibration_reset_legs','Center changed')
    assert widget.calibration_reset_button.isEnabled()
    assert 'Center changed' in widget.calibration_feedback.text()


def test_move_all_requires_confirmation_and_armed_idle_robot(window):
    widget,backend=window;widget.calibration_dialog()
    for telemetry in (state(widget),dict(state(widget,armed=True),bus_ready=False),
                      dict(state(widget,armed=True),script={'active':'wait'})):
        widget.on_telemetry(telemetry)
        assert not widget.calibration_move_button.isEnabled()
    telemetry=state(widget,armed=True)
    widget.on_telemetry(telemetry)
    widget.calibration_move_button.click()
    widget.on_telemetry(state(widget))
    assert widget.overlays[-1]==widget.calibration_panel
    widget.on_telemetry(telemetry)
    widget.calibration_move_button.click()
    assert not any(kind.startswith('servo') or kind=='arm' for kind,_ in backend.calls)
    find_button(widget.overlays[-1],'Confirm move').click()
    kind,payload=backend.calls[-1]
    assert kind=='servo_calibration_move' and payload['raw_deg']==120
    assert len(payload['joints'])==10 and set(payload['joints'])==set(widget.config['joints'])
    assert not widget.calibration_move_button.isEnabled()
    telemetry['calibration']['busy']=True
    widget.on_completed(kind,{'telemetry':telemetry})
    assert not widget.calibration_move_button.isEnabled()
    widget.on_telemetry(state(widget,armed=True))
    assert widget.calibration_move_button.isEnabled()

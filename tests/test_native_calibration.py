"""Calibration UI uses raw servo feedback, never command targets."""
import copy
import math
from test_native_controller import app, window


def state(widget,raw=123.5,busy=False):
    assignments=copy.deepcopy(widget.config['joints'])
    return {'armed':True,'setup':{'assignments':assignments},
            'calibration':{'joint':'fl_hip','raw_deg':raw,'busy':busy,'read_at':1}}


def test_raw_reference_and_jogs_are_explicit_and_all_legs_excludes_arm(window):
    widget,backend=window;widget.calibration_dialog()
    initial=len(backend.calls)
    widget.calibration_move('legs');assert len(backend.calls)==initial
    widget.on_telemetry(state(widget));widget.calibration_supported.setChecked(True)
    widget.calibration_move('legs')
    kind,payload=backend.calls[-1]
    assert kind=='servo_calibration_move' and payload['raw_deg']==120
    assert set(payload['joints'])=={leg+'_'+joint for leg in ('fl','fr','rl','rr') for joint in ('hip','knee')}
    widget.calibration_move('leg')
    assert backend.calls[-1]==('servo_calibration_move',{'joints':['fl_hip','fl_knee'],'raw_deg':120})
    widget.calibration_move('joint',-1)
    assert backend.calls[-1]==('servo_calibration_move',{'joints':['fl_hip'],'delta_deg':-1})


def test_capture_uses_measured_feedback_and_compare_saved_zero(window):
    widget,backend=window;widget.calibration_dialog()
    widget.calibration_read()
    assert backend.calls[-1]==('servo_calibration_read',{'joint':'fl_hip'})
    telemetry=state(widget);telemetry['setup']['assignments']['fl_hip']['zero_deg']=121.5
    widget.on_telemetry(telemetry)
    assert 'Actual: 123.50' in widget.calibration_feedback.text()
    assert 'Saved straight: 121.50' in widget.calibration_feedback.text()
    widget.calibration_capture()
    assert backend.calls[-1]==('servo_calibration_capture',{'joint':'fl_hip','expected_zero_deg':121.5})
    assert not widget.calibration_capture_button.isEnabled()


def test_move_target_is_not_feedback_and_busy_blocks_capture(window):
    widget,backend=window;widget.calibration_dialog()
    for raw,busy in [(None,True),(125,True),(None,False)]:
        widget.on_telemetry(state(widget,raw,busy))
        assert not widget.calibration_capture_button.isEnabled()
        before=len(backend.calls);widget.calibration_capture();assert len(backend.calls)==before
    widget.on_telemetry(state(widget,125,False))
    assert widget.calibration_capture_button.isEnabled()
    widget.calibration_joint.setCurrentIndex(1)
    assert not widget.calibration_capture_button.isEnabled()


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

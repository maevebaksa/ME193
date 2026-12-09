"""Calibration UI uses raw servo feedback, never command targets."""
import copy
import math
from test_native_controller import app, window


def state(widget,raw=123.5,busy=False):
    assignments=copy.deepcopy(widget.config['joints'])
    return {'armed':True,'setup':{'assignments':assignments},
            'calibration':{'joint':'fl_hip','raw_deg':raw,'busy':busy,'read_at':1}}


def test_single_raw_reference_button_includes_all_ten_motors(window):
    from PySide6.QtWidgets import QPushButton
    widget,backend=window;widget.calibration_dialog()
    initial=len(backend.calls)
    widget.calibration_move('all');assert len(backend.calls)==initial
    widget.on_telemetry(state(widget));widget.calibration_supported.setChecked(True)
    widget.calibration_move('all')
    kind,payload=backend.calls[-1]
    assert kind=='servo_calibration_move' and payload['raw_deg']==120
    assert set(payload['joints'])=={leg+'_'+joint for leg in ('fl','fr','rl','rr') for joint in ('hip','knee')}|{'arm_l','arm_r'}
    labels=[b.text() for b in widget.calibration_panel.findChildren(QPushButton)]
    assert [s for s in labels if '120°' in s]==['All 10 motors → 120°']
    assert 'Read actual angle' not in labels and 'Advanced numeric trim' not in labels
    widget.calibration_move('joint',-1)
    assert backend.calls[-1]==('servo_calibration_move',{'joints':['fl_hip'],'delta_deg':-1})


def test_capture_uses_measured_feedback_and_compare_saved_zero(window):
    widget,backend=window;widget.calibration_dialog()
    widget.calibration_supported.setChecked(True)
    telemetry=state(widget);telemetry['setup']['assignments']['fl_hip']['zero_deg']=121.5
    widget.on_telemetry(telemetry)
    assert 'Saved straight: 121.50' in widget.calibration_feedback.text()
    widget.calibration_capture()
    assert backend.calls[-1]==('servo_calibration_capture',{'joint':'fl_hip','expected_zero_deg':121.5})
    assert not widget.calibration_capture_button.isEnabled()


def test_capture_reads_fresh_on_pi_without_separate_read_and_busy_blocks_it(window):
    widget,backend=window;widget.calibration_dialog()
    widget.calibration_supported.setChecked(True)
    for raw,busy in [(None,True),(125,True)]:
        widget.on_telemetry(state(widget,raw,busy))
        assert not widget.calibration_capture_button.isEnabled()
        before=len(backend.calls);widget.calibration_capture();assert len(backend.calls)==before
    widget.on_telemetry(state(widget,None,False))
    assert widget.calibration_capture_button.isEnabled()
    widget.calibration_joint.setCurrentIndex(1)
    assert widget.calibration_capture_button.isEnabled()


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

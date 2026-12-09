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
    for label,command in [('Home','home'),('Stand','startup')]:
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


def test_y_grabs_and_a_activates_focused_control(window):
    widget,backend=window
    widget.preview=False;widget.active=True;widget.page=0
    widget.gamepad=SimpleNamespace(poll=lambda:((0,0,0,0),{'y'},True))
    widget.tick()
    assert backend.calls[-1]==('grip',{'closed':True})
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

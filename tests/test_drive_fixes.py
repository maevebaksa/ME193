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

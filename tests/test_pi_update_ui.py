"""Update Pi UI flow and host-bound profile selection without robot access."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from PySide6.QtWidgets import QPushButton
from test_native_controller import app,window,until

ROOT=Path(__file__).resolve().parents[1]


def begin_update(widget,backend):
    calls=[]
    backend.update_pi=lambda *args:calls.append(args) or True
    widget.ssh_pair_dialog(update_pi=True)
    widget.ssh_host.setText('pi.local');widget.ssh_user.setText('maeve');widget.ssh_password.setText('ssh-password')
    widget.start_ssh_pair()
    return calls


def test_update_pi_button_opens_update_dialog(window):
    widget,backend=window
    buttons=[b for b in widget.findChildren(QPushButton) if b.text()=='Update Pi']
    assert len(buttons)==1
    widget.set_page(widget.pages.count()-1)
    buttons[0].click()
    assert widget.ssh_is_update and widget.ssh_fetch.text()=='Update Pi'
    assert widget.ssh_panel.isVisible()


def test_update_pi_sends_credentials_and_clears_password(window):
    widget,backend=window
    calls=begin_update(widget,backend)
    assert calls==[('pi.local','maeve','ssh-password',widget.config_dir,22)]
    assert widget.updating and widget.ssh_busy
    assert not widget.ssh_password.text()
    assert not widget.application_update_button.isEnabled()


def test_update_pi_failure_unlocks_correctable_fields(window):
    widget,backend=window;begin_update(widget,backend)
    widget.on_failed('pi_update','Wrong account')
    assert not widget.updating and not widget.ssh_busy
    assert widget.application_update_button.isEnabled() and widget.ssh_fetch.isEnabled()
    assert widget.ssh_host.isEnabled() and widget.ssh_user.isEnabled() and widget.ssh_port.isEnabled()
    assert 'Wrong account' in widget.ssh_status.text()


def test_update_pi_completion_saves_host_profile_then_restarts(window,monkeypatch):
    widget,backend=window;begin_update(widget,backend);restarts=[]
    monkeypatch.setattr(widget,'restart_after_update',lambda:restarts.append(True))
    widget.on_completed('pi_update',{'host':'pi.local','updated':True})
    assert json.loads((widget.config_dir/'hardware-profile.json').read_text())=={
        'host':'pi.local','model_id':'me193-hardware-outward120-v2'}
    assert restarts==[True] and widget.ssh_panel is None


def test_update_pi_profile_write_failure_is_reported_not_restarted(window,monkeypatch):
    widget,backend=window;begin_update(widget,backend);restarts=[]
    def fail(*args):raise OSError('disk full')
    monkeypatch.setattr(widget,'save',fail)
    monkeypatch.setattr(widget,'restart_after_update',lambda:restarts.append(True))
    widget.on_completed('pi_update',{'host':'pi.local','updated':True})
    assert not restarts and not widget.updating
    assert widget.application_update_button.isEnabled()


def test_drive_does_not_show_static_explanatory_labels(window):
    widget,backend=window;widget.set_page(0)
    assert not widget.gamepad_label.isVisible()
    assert not widget.drive_status.isVisible()
    assert not widget.input_hint.isVisible()
    assert widget.hold_button.isVisible()


def test_backend_disarms_before_ssh_update_and_unlocks_after_completion(app,tmp_path,monkeypatch):
    from me193.controller.native_core import Backend
    from me193.controller import pi_update
    calls=[];completed=[]
    def update(*args):calls.append('ssh-update');return {'host':'pi.local','updated':True}
    monkeypatch.setattr(pi_update,'update_pi',update)
    backend=Backend();backend.connected=True
    backend.client=SimpleNamespace(last_reply=True,command=lambda kind:calls.append(kind))
    backend.completed.connect(lambda kind,result:completed.append(kind))
    try:
        assert backend.update_pi('pi.local','maeve','secret',tmp_path)
        until(lambda:'pi_update' in completed)
        assert calls[:2]==['disarm','ssh-update']
        assert not backend._updating and not backend.connected
    finally:backend.shutdown()


@pytest.mark.parametrize('selected_host,expected_model',[
    ('pi.local','me193-hardware-outward120-v2'),('other.local','me193-demo-v1')])
def test_main_applies_updated_profile_only_to_matching_host(tmp_path,monkeypatch,selected_host,expected_model):
    from me193.controller import __main__ as launcher,native,native_core
    import PySide6.QtWidgets as widgets
    import PySide6.QtCore as core
    (tmp_path/'hardware-profile.json').write_text(json.dumps({'host':'pi.local','model_id':'me193-hardware-outward120-v2'}))
    capture={}
    class App:
        def __init__(self,*args):pass
        def setApplicationName(self,*args):pass
        def setOrganizationName(self,*args):pass
        def exec(self):return 0
    class Window:
        def __init__(self,backend,config,gaits,**kwargs):capture.update(config=config,gaits=gaits)
        def show(self):pass
    monkeypatch.setattr(widgets,'QApplication',App)
    monkeypatch.setattr(core.QTimer,'singleShot',lambda *args:None)
    monkeypatch.setattr(native,'MissionControl',Window)
    monkeypatch.setattr(native_core,'Backend',lambda *args:SimpleNamespace(shutdown=lambda:None))
    monkeypatch.delenv('ME193_TOKEN',raising=False)
    monkeypatch.setattr(launcher.sys,'argv',['controller','--robot',selected_host,'--config',str(ROOT/'configs/robot.json'),'--gaits',str(ROOT/'gaits'),'--state-dir',str(tmp_path)])
    assert launcher.main()==0
    if selected_host=='pi.local':
        assert capture['config']['model_id']==expected_model
        assert capture['gaits']==ROOT/'gaits/forward120'
    else:
        assert capture['config']==json.loads((ROOT/'configs/robot.json').read_text())
        assert capture['gaits']==ROOT/'gaits'


def test_imu_setup_from_drive(window):
    from test_native_controller import find_button
    w,b=window
    calls=[]
    b.update_pi=lambda *args,**kw:calls.append((args,kw)) or True
    w.ip.setText('pi.local')
    w.imu_button.click()
    find_button(w,'Set up inverted IMU on Pi').click()
    assert w.ssh_host.isReadOnly()
    w.ssh_user.setText('maeve')
    w.ssh_password.setText('secret')
    w.ssh_fetch.click()
    assert calls==[(('pi.local','maeve','secret',w.config_dir,22),{'imu_setup':True})]
    assert not w.ssh_password.text()
    w.on_completed('pi_update',{'imu_setup':True,'updated':True,'host':'pi.local'})
    assert not w.updating and not w.ssh_busy and not w.ssh_panel
    assert b.calls[-1][0]=='connect'

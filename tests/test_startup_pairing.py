"""Saved SSH credentials and startup reconnect without any real networking."""
from pathlib import Path
from types import SimpleNamespace
import pytest
from me193.controller.__main__ import startup_connection
from me193.controller.pairing import save_pairing,load_pairing
from test_native_controller import app, window


@pytest.mark.parametrize('host,port,token,expected',[
    (None,None,'',('pi.local',19301,'saved')),
    ('pi.local',None,'',('pi.local',19301,'saved')),
    (None,19301,'',('pi.local',19301,'saved')),
    ('other.local',None,'',('other.local',19301,'')),
    (None,19300,'',('pi.local',19300,'')),
    ('127.0.0.1',19300,'',('127.0.0.1',19300,'')),
    (None,None,'environment',('pi.local',19301,'environment')),
    ('other.local',19302,'environment',('other.local',19302,'environment')),
])
def test_saved_endpoint_overrides_do_not_leak_secret(tmp_path,host,port,token,expected):
    save_pairing(tmp_path,'pi.local',19301,'saved')
    assert startup_connection(tmp_path,host,port,token)==expected
    assert load_pairing(tmp_path)['token']=='saved'


def test_first_run_defaults(tmp_path):
    assert startup_connection(tmp_path)==('127.0.0.1',19300,'')


def test_ssh_success_is_saved_before_refused_udp(window,monkeypatch):
    widget,backend=window; widget.on_connected(False)
    widget.ssh_pair_dialog()
    widget.port.setValue(19302)
    calls=[]
    def refused(host,port,token):
        calls.append((host,port,token))
        assert load_pairing(widget.config_dir)==dict(host=host,port=port,token=token)
        widget.on_failed('connect','Connection refused')
        return False
    monkeypatch.setattr(backend,'connect_robot',refused)
    widget.on_completed('ssh_pair',dict(host='pi.local',token='saved-before-udp'))
    assert calls==[('pi.local',19302,'saved-before-udp')]
    assert load_pairing(widget.config_dir)['token']=='saved-before-udp'
    assert not any(kind=='arm' for kind,payload in backend.calls)


def test_main_reconnects_saved_endpoint_with_status_only(app,tmp_path,monkeypatch):
    from me193.controller import __main__ as launcher,native,native_core
    from PySide6 import QtCore,QtWidgets
    root=Path(__file__).resolve().parents[1]; calls=[]
    save_pairing(tmp_path,'saved-pi.local',19302,'saved-token')
    monkeypatch.delenv('ME193_TOKEN',raising=False)
    monkeypatch.setattr(launcher.sys,'argv',['controller','--config',str(root/'configs/robot.json'),'--gaits',str(root/'gaits'),'--state-dir',str(tmp_path)])
    monkeypatch.setattr(QtWidgets,'QApplication',lambda *a:SimpleNamespace(exec=lambda:0,setApplicationName=lambda *a:None,setOrganizationName=lambda *a:None))
    def backend(*args):
        calls.append(('backend',args))
        return SimpleNamespace(connect_robot=lambda *args:calls.append(('connect',args)),shutdown=lambda:calls.append(('shutdown',())))
    monkeypatch.setattr(native_core,'Backend',backend)
    monkeypatch.setattr(native,'MissionControl',lambda *a,**kw:SimpleNamespace(show=lambda:None))
    monkeypatch.setattr(QtCore.QTimer,'singleShot',lambda delay,callback:callback())
    assert launcher.main()==0
    assert calls==[('backend',('saved-pi.local',19302,'saved-token')),('connect',('saved-pi.local',19302,'saved-token')),('shutdown',())]

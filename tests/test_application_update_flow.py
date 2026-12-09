"""Application update integration; all network/install/restart effects are mocked."""
import threading
from types import SimpleNamespace

import pytest
pytest.importorskip('PySide6')
from test_native_controller import app, window, until
from me193.controller.native_core import Backend
from me193.controller import app_update


@pytest.mark.parametrize('disarm_fails', [False, True])
def test_update_requires_successful_disarm_before_installer(app, monkeypatch, disarm_fails):
    calls=[]; results=[]; errors=[]
    backend=Backend();backend.connected=True
    def command(kind, payload=None):
        calls.append(kind)
        if disarm_fails: raise OSError('disarm unavailable')
        return {}
    backend.client=SimpleNamespace(last_reply={}, command=command)
    monkeypatch.setattr(app_update,'update_application',lambda *a: calls.append('install') or {'updated':True})
    backend.completed.connect(lambda kind,result: results.append(kind))
    backend.failed.connect(lambda kind,error: errors.append(kind))
    try:
        assert backend.update_software()
        until(lambda:'software_update' in results+errors)
        assert calls==(['disarm'] if disarm_fails else ['disarm','install'])
        assert ('software_update' in errors)==disarm_fails
        assert not backend._updating
        assert not backend.connected
    finally:backend.shutdown()


@pytest.mark.parametrize('update_fails',[False,True])
def test_emergency_stop_during_update_does_not_swallow_completion(app,monkeypatch,update_fails):
    entered=threading.Event();release=threading.Event();results=[];errors=[];calls=[]
    backend=Backend();backend.connected=True
    backend.client=SimpleNamespace(last_reply={},command=lambda kind,payload=None:calls.append(kind) or {})
    backend.demo_mode_handler=lambda setup:calls.append('unexpected_demo_switch')
    def update(*args):
        entered.set();release.wait(3)
        if update_fails:raise RuntimeError('dependency install failed')
        return {'updated':True}
    monkeypatch.setattr(app_update,'update_application',update)
    backend.completed.connect(lambda kind,result:results.append(kind))
    backend.failed.connect(lambda kind,error:errors.append(kind))
    try:
        assert backend.update_software();until(entered.is_set)
        for kind in ('arm','manual','pump','gait_select'):
            assert not backend.command(kind,{})
        assert not backend.connect_robot('localhost',19300,'x')
        assert not backend.switch_demo_mode(True)
        assert backend.command('estop');until(lambda:'estop' in calls)
        release.set();until(lambda:'software_update' in results+errors)
        assert not backend._updating
        assert ('software_update' in errors)==update_fails
    finally:release.set();backend.shutdown()


def test_ui_update_failure_unlocks_and_success_requests_restart(window,monkeypatch):
    widget,backend=window
    monkeypatch.setattr(backend,'update_software',lambda:True,raising=False)
    widget.application_update()
    assert widget.updating and not widget.application_update_button.isEnabled()
    widget.on_failed('software_update','mock failure')
    assert not widget.updating and widget.application_update_button.isEnabled()
    restarted=[]
    monkeypatch.setattr(widget,'restart_after_update',lambda:restarted.append(True))
    widget.application_update();widget.on_completed('software_update',{'updated':True})
    assert restarted==[True]
    widget.updating=False


def test_restart_after_update_stops_timers_and_exits42(window,monkeypatch):
    from me193.controller import native
    widget,_=window; exits=[]
    monkeypatch.setattr(native,'QApplication',SimpleNamespace(instance=lambda:SimpleNamespace(exit=exits.append)))
    widget.restart_after_update()
    assert exits==[42]
    assert all(not timer.isActive() for timer in (widget.timer,widget.heartbeat,widget.update_timer))


def test_launcher_restart_preserves_original_arguments_and_cleans_backend(tmp_path,monkeypatch):
    from me193.controller import __main__ as launcher, native, native_core
    from PySide6 import QtWidgets
    from pathlib import Path
    root=Path(__file__).resolve().parents[1]; events=[]
    args=['me193.controller','--robot','pi.local','--robot-port','19301','--config',str(root/'configs/robot.json'),'--gaits',str(root/'gaits'),'--state-dir',str(tmp_path),'--fullscreen']
    monkeypatch.setattr(launcher.sys,'argv',args)
    monkeypatch.delenv('ME193_TOKEN',raising=False)
    monkeypatch.setattr(QtWidgets,'QApplication',lambda *a:SimpleNamespace(exec=lambda:42,setApplicationName=lambda *a:None,setOrganizationName=lambda *a:None))
    monkeypatch.setattr(native_core,'Backend',lambda *a:SimpleNamespace(shutdown=lambda:events.append('shutdown')))
    monkeypatch.setattr(native,'MissionControl',lambda *a,**kw:SimpleNamespace(showFullScreen=lambda:events.append('fullscreen')))
    monkeypatch.setattr(launcher.os,'execv',lambda path,argv:events.append((path,argv)))
    assert launcher.main()==42
    assert events[:2]==['fullscreen','shutdown']
    assert events[2]==(launcher.sys.executable,[launcher.sys.executable,'-m','me193.controller',*args[1:]])

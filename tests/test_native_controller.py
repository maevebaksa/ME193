"""Native Qt widget and direct-UDP interoperability tests; no browser or server."""
import copy
import json
import os
from pathlib import Path
import socket
import threading
import time

os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import pytest
pytest.importorskip('PySide6')
from PySide6.QtCore import QObject, Signal, QEvent, Qt
from PySide6.QtWidgets import QApplication, QPushButton
from PySide6.QtGui import QFontDatabase
from PySide6.QtTest import QTest

from me193.controller.native_core import Backend
from me193.robot.runtime import RobotRuntime

ROOT=Path(__file__).resolve().parents[1]

@pytest.fixture(scope='module')
def app():
    application=QApplication.instance() or QApplication([])
    # Windows offscreen QPA does not discover system fonts as the real desktop does.
    for name in ('segoeui.ttf','seguisb.ttf','segoeuib.ttf'):
        font=Path('C:/Windows/Fonts')/name
        if font.exists():QFontDatabase.addApplicationFont(str(font))
    return application

def until(predicate,timeout=3000):
    end=time.monotonic()+timeout/1000
    while not predicate() and time.monotonic()<end: QTest.qWait(10)
    assert predicate(), 'Qt asynchronous operation did not complete'

@pytest.fixture
def udp_robot():
    config=json.loads((ROOT/'configs/robot.json').read_text())
    gait=json.loads((ROOT/'gaits/demo-trot.json').read_text())
    runtime=RobotRuntime(config,[gait],token='native-test')
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1',0));sock.settimeout(.02)
    stop=threading.Event();errors=[]
    def serve():
        try:
            while not stop.is_set():
                try:
                    packet,address=sock.recvfrom(65535)
                    response=runtime.receive(json.loads(packet),address)
                    sock.sendto(json.dumps(response).encode(),address)
                except socket.timeout:pass
                runtime.tick()
        except Exception as exc:errors.append(exc)
    thread=threading.Thread(target=serve,daemon=True);thread.start()
    yield runtime,sock.getsockname()[1]
    stop.set();thread.join(2);sock.close();runtime.stop()
    assert not errors

def test_native_backend_direct_udp_lifecycle_and_outputs(app,udp_robot):
    runtime,port=udp_robot;backend=Backend(port=port,token='native-test')
    completed=[];failures=[];telemetry=[]
    backend.completed.connect(lambda kind,result:completed.append(kind))
    backend.failed.connect(lambda kind,error:failures.append((kind,error)))
    backend.telemetry.connect(telemetry.append)
    try:
        assert backend.connect_robot('127.0.0.1',port,'native-test')
        until(lambda:backend.connected)
        assert backend.command('arm');until(lambda:'arm' in completed)
        assert backend.command('pump',{'enabled':True});until(lambda:'pump' in completed)
        assert runtime.hardware.outputs=={'pump':True,'valve':True}
        assert backend.command('grip',{'closed':False});until(lambda:'grip' in completed)
        assert runtime.hardware.outputs=={'pump':False,'valve':False}
        assert backend.command('estop');until(lambda:'estop' in completed)
        assert not runtime.armed and runtime.estop
        assert telemetry[-1]['estop']
        assert not failures
    finally:backend.shutdown()

def test_native_backend_urgent_stop_cancels_queued_work(app):
    backend=Backend();backend.connected=True
    entered=threading.Event();release=threading.Event();calls=[];delivered=[]
    class Client:
        def command(self,kind,payload=None):
            calls.append(kind)
            if kind=='manual':entered.set();release.wait(2)
            return {'telemetry':{'state':kind}}
    backend.client=Client();backend.telemetry.connect(lambda t:delivered.append(t['state']))
    try:
        assert backend.command('manual',{'forward':1})
        until(entered.is_set)
        assert backend.command('pump',{'enabled':True})
        assert backend.command('estop')
        until(lambda:'estop' in delivered)
        release.set();until(lambda:not backend._pending)
        QTest.qWait(30)
        assert calls==['manual','estop']
        assert delivered==['estop']
    finally:release.set();backend.shutdown()

def test_native_backend_rejects_nonfinite_before_wire(app):
    backend=Backend();backend.connected=True;failures=[]
    backend.failed.connect(lambda kind,error:failures.append((kind,error)))
    try:
        assert not backend.command('manual',{'forward':float('nan')})
        assert failures and not backend._pending
    finally:backend.shutdown()

def test_native_neutral_release_cannot_be_dropped_behind_pending_motion(app):
    backend=Backend();backend.connected=True;entered=threading.Event();release=threading.Event();calls=[];done=[]
    class Client:
        def command(self,kind,payload=None):
            calls.append((kind,payload))
            if kind=='manual' and payload.get('forward')==1:entered.set();release.wait(2)
            return {'telemetry':{'neutral':not bool((payload or {}).get('forward'))}}
    backend.client=Client();backend.completed.connect(lambda kind,result:done.append(kind))
    try:
        backend.command('manual',{'forward':1});until(entered.is_set)
        assert backend.command('manual',{'forward':0,'turn':0,'arm_x':0,'arm_y':0})
        until(lambda:'stop_motion' in done)
        assert calls[1][1]['forward']==0
        release.set();until(lambda:not backend._pending)
        assert done==['stop_motion']
    finally:release.set();backend.shutdown()

def test_native_neutral_release_bypasses_wire_lock(app,udp_robot):
    runtime,port=udp_robot;backend=Backend(port=port,token='native-test');done=[]
    backend.completed.connect(lambda kind,result:done.append(kind))
    try:
        backend.connect_robot('127.0.0.1',port,'native-test');until(lambda:backend.connected)
        backend.command('arm');until(lambda:runtime.armed)
        backend.command('manual',{'forward':1});until(lambda:runtime.manual['forward']==1)
        backend.client.wire_lock.acquire()
        try:
            backend.command('manual',{'forward':0})
            until(lambda:'stop_motion' in done)
            assert runtime.manual['forward']==0
        finally:backend.client.wire_lock.release()
    finally:backend.shutdown()

def test_deck_pump_hold_release_over_udp(app,udp_robot):
    runtime,port=udp_robot
    backend=Backend(port=port,token='native-test')
    try:
        backend.connect_robot('127.0.0.1',port,'native-test')
        until(lambda:backend.connected)
        backend.command('arm')
        until(lambda:runtime.armed)
        assert backend.command('grip_pump')
        until(lambda:runtime.hardware.outputs=={'pump':True,'valve':True})
        assert backend.command('grip_hold')
        until(lambda:runtime.hardware.outputs=={'pump':False,'valve':True})
        assert backend.command('grip',{'closed':False})
        until(lambda:runtime.hardware.outputs=={'pump':False,'valve':False})
        assert runtime.armed
    finally:backend.shutdown()

def test_native_demo_mode_switch_disarms_before_handler_and_reconnects(app,udp_robot):
    runtime,port=udp_robot;backend=Backend(port=port,token='native-test');calls=[]
    def switch(setup):
        assert not runtime.armed
        calls.append(setup);runtime.setup=setup
    backend.demo_mode_handler=switch
    try:
        backend.connect_robot('127.0.0.1',port,'native-test');until(lambda:backend.connected)
        backend.command('arm');until(lambda:runtime.armed)
        backend.switch_demo_mode(True)
        until(lambda:backend.connected and calls==[True])
        assert runtime.setup
        backend.switch_demo_mode(False)
        until(lambda:backend.connected and calls==[True,False])
        assert not runtime.setup
    finally:backend.shutdown()

def test_native_backend_shutdown_disarms_current_robot(app,udp_robot):
    runtime,port=udp_robot;backend=Backend(port=port,token='native-test')
    backend.connect_robot('127.0.0.1',port,'native-test');until(lambda:backend.connected)
    backend.command('arm');until(lambda:runtime.armed)
    backend.shutdown();until(lambda:not runtime.armed)

def test_native_backend_real_udp_motor_readdress_and_rediscovery(app,udp_robot):
    runtime,port=udp_robot;runtime.setup=True
    backend=Backend(port=port,token='native-test');completed=[];failures=[]
    backend.completed.connect(lambda kind,result:completed.append(kind))
    backend.failed.connect(lambda kind,error:failures.append((kind,error)))
    try:
        backend.connect_robot('127.0.0.1',port,'native-test');until(lambda:backend.connected)
        backend.command('setup_scan');until(lambda:'setup_scan' in completed)
        old=runtime.detected[0]['id'];existing={d['id'] for d in runtime.detected}
        new=next(n for n in (51,52,61,62) if n not in existing)
        backend.command('setup_identify',{'id':old,'delta_deg':3});until(lambda:'setup_identify' in completed)
        backend.command('setup_readdress',{'id':old,'new_id':new});until(lambda:'setup_readdress' in completed)
        assert runtime.last_readdress['status']=='verified'
        completed.clear();backend.command('setup_scan');until(lambda:'setup_scan' in completed)
        ids={d['id'] for d in runtime.detected}
        assert new in ids and old not in ids
        assert not failures
    finally:backend.shutdown()

class FakeBackend(QObject):
    telemetry=Signal(dict)
    completed=Signal(str,object)
    failed=Signal(str,str)
    connected_changed=Signal(bool)
    host='127.0.0.1';port=19300;token=''
    def __init__(self):
        super().__init__();self.calls=[];self.closed=False
    def command(self,kind,payload=None):self.calls.append((kind,payload or {}));return True
    def connect_robot(self,*args):self.calls.append(('connect',args))
    def download_gaits(self,*args):self.calls.append(('download',args))
    def shutdown(self):self.closed=True


@pytest.mark.parametrize('model',['passive','bracket'])
def test_passive_model_ui_displays_pad_requirement_and_only_ten_servo_assignments(app,tmp_path,model):
    from me193.controller.native import MissionControl
    from me193.shared import LOGICAL_SERVO_IDS
    config=json.loads((ROOT/f'configs/robot-cad-{model}.json').read_text())
    backend=FakeBackend();widget=MissionControl(backend,config,ROOT/f'gaits/cad-{model}',config_dir=tmp_path,preview=True)
    try:
        widget.timer.stop();widget.heartbeat.stop();widget.update_timer.stop()
        widget.on_telemetry({'gait':config['default_gait'],'armed':False,'outputs':{},'setup':{}})
        text=widget.drive_status.text().lower()
        assert 'grippy' in text and 'all four' in text and 'slippery rear' in text
        widget.setup_dialog()
        assignments={item[1] for item in widget.assignment_choice.items}
        assert assignments==set(LOGICAL_SERVO_IDS)
        assert not any('pin' in name for name in assignments)
    finally:widget.close();widget.deleteLater();app.processEvents()

@pytest.fixture
def window(app,tmp_path):
    from me193.controller.native import MissionControl
    backend=FakeBackend();config=json.loads((ROOT/'configs/robot.json').read_text())
    widget=MissionControl(backend,config,ROOT/'gaits',config_dir=tmp_path,preview=True)
    widget.show();QTest.qWait(30);widget.on_connected(True)
    widget.timer.stop();widget.heartbeat.stop();widget.update_timer.stop()
    yield widget,backend
    widget.close();widget.deleteLater();app.processEvents()

def find_button(widget,text):
    matches=[b for b in widget.findChildren(QPushButton) if b.text()==text]
    assert len(matches)==1,(text,len(matches))
    return matches[0]


def test_drive_arm_setup_note_tracks_active_gait_without_motion(window):
    widget,backend=window
    gait=copy.deepcopy(widget.gaits[0]);gait['id']='tucked-test'
    note='Home after selecting: both arm motors tuck to -0.6 rad.'
    gait.setdefault('metadata',{})['arm_pose_note']=note
    widget.gaits.append(gait);before=list(backend.calls)
    widget.on_telemetry({'gait':gait['id'],'outputs':{},'setup':{}})
    assert note in widget.drive_status.text()
    assert backend.calls==before
    widget.on_telemetry({'gait':'missing-gait','outputs':{},'setup':{}})
    assert note not in widget.drive_status.text()
    assert backend.calls==before

def test_native_pneumatics_panel_buttons_visible_and_emit_commands(window):
    widget,backend=window
    assert widget.size().width()==1280 and widget.size().height()==800
    find_button(widget,'Pneumatics').click();QTest.qWait(20)
    for name,kind,enabled in [('Pump on','pump',True),('Pump off','pump',False),('Valve on','valve',True),('Valve off','valve',False)]:
        control=find_button(widget,name)
        assert control.isVisibleTo(widget)
        position=control.mapTo(widget,control.rect().topLeft())
        assert position.x()>=0 and position.y()>=0
        assert position.x()+control.width()<=1280
        assert position.y()+control.height()<=800
        QTest.mouseClick(control,Qt.LeftButton)
        assert backend.calls[-1]==(kind,{'enabled':enabled})

def test_native_wizard_scan_identify_assignment_readdress_and_complete(window):
    widget,backend=window;widget.set_page(3);widget.setup_dialog();QTest.qWait(20)
    QTest.mouseClick(find_button(widget,'1 · Scan'),Qt.LeftButton)
    assert backend.calls[-1]==('setup_scan',{})
    widget.render_setup({'detected':[{'id':8,'angle_deg':120}], 'assignments':{}})
    widget.identify_motor();assert backend.calls[-1]==('setup_identify',{'id':8,'delta_deg':3})
    widget.new_motor_id.setValue(11);widget.readdress_motor()
    assert backend.calls[-1]==('setup_readdress',{'id':8,'new_id':11})
    widget.render_setup({'detected':[{'id':11,'angle_deg':120}], 'last_readdress':{'old_id':8,'new_id':11,'status':'verified'}})
    assert widget.motor_choice.currentData()==11
    widget.assign_motor();kind,payload=backend.calls[-1]
    assert kind=='setup_assign' and payload['id']==11 and payload['joint']=='fl_hip'
    before=len(backend.calls);widget.complete_setup();assert len(backend.calls)==before
    widget.setup_confirm.setChecked(True);widget.complete_setup()
    assert backend.calls[-1]==('setup_complete',{'confirmed':True})

def test_native_focus_loss_and_close_stop_intent(window):
    widget,backend=window;widget.held=True;widget.touch_move=(1,1)
    widget.app_state(Qt.ApplicationInactive)
    assert not widget.active and not widget.held and widget.touch_move==(0,0)
    assert backend.calls[-1]==('manual',{'forward':0,'turn':0,'arm_x':0,'arm_y':0})
    before=len(backend.calls);widget.preview=False;widget.send_heartbeat()
    assert len(backend.calls)==before
    widget.close();assert backend.closed

def test_native_gamepad_deadman_and_two_stick_mapping(window):
    widget,backend=window;widget.preview=False;widget.active=True
    class Gamepad:
        buttons=set()
        def poll(self):return (.4,-.6,.3,-.2),self.buttons,True
    pad=Gamepad();widget.gamepad=pad
    widget.tick();assert not backend.calls
    pad.buttons={'lb'};widget.last_drive=0;widget.tick()
    assert backend.calls[-1]==('manual',{'forward':.6,'turn':.4,'arm_x':.3,'arm_y':.2})
    pad.buttons=set();widget.tick()
    assert backend.calls[-1]==('manual',{'forward':0,'turn':0,'arm_x':0,'arm_y':0})
    pad.buttons={'x'};widget.tick();assert backend.calls[-1]==('grip_pump',{})
    widget.next_pump_refresh=0;widget.tick();assert backend.calls[-1]==('grip_pump',{})
    pad.buttons=set();widget.tick();assert backend.calls[-1]==('grip_hold',{})
    pad.buttons={'x'};widget.tick();assert backend.calls[-1]==('grip_pump',{})
    pad.buttons={'x','y'};widget.tick();assert backend.calls[-1]==('grip',{'closed':False})
    widget.on_completed('grip',{})
    before=len(backend.calls)
    pad.buttons={'x'};widget.tick()
    pad.buttons=set();widget.tick()
    assert len(backend.calls)==before

def test_touch_pump_and_hold(window):
    widget,backend=window
    widget.active=True
    control=find_button(widget,'X  Hold to pump')
    QTest.mousePress(control,Qt.LeftButton)
    assert backend.calls[-1]==('grip_pump',{})
    QTest.mouseRelease(control,Qt.LeftButton)
    assert backend.calls[-1]==('grip_hold',{})
    find_button(widget,'Y  Release').click()
    assert backend.calls[-1]==('grip',{'closed':False})

def test_native_gait_selection_waits_for_upload_ack(window):
    widget,backend=window;widget.select_gait()
    assert backend.calls[-1][0]=='manual'
    widget.on_completed('stop_motion',{})
    assert backend.calls[-1][0]=='gait_upload'
    identity=backend.calls[-1][1]['gait']['id']
    widget.on_completed('gait_upload',{})
    assert backend.calls[-1]==('gait_select',{'id':identity})

def test_native_panels_remain_inside_deck_viewport(window):
    widget,backend=window
    for page in range(4):
        widget.set_page(page);QTest.qWait(15)
        assert widget.width()==1280 and widget.height()==800
        for control in widget.pages.currentWidget().findChildren(QPushButton):
            if control.isVisibleTo(widget):
                point=control.mapTo(widget,control.rect().topLeft())
                assert 0<=point.x() and point.x()+control.width()<=1280,control.text()
                assert 0<=point.y() and point.y()+control.height()<=800,control.text()
    for opener in (widget.setup_dialog,widget.diagnostics_dialog):
        opener();QTest.qWait(20);panel=widget.overlays[-1]
        assert panel.panel.width()<=820
        origin=panel.panel.mapTo(widget,panel.panel.rect().topLeft())
        assert origin.y()+panel.panel.height()<=800
        assert panel.scroll.widget().width()<=panel.scroll.viewport().width()
        assert panel.scroll.verticalScrollBar().maximum()>0
        panel.reject();QTest.qWait(10)


def test_center_trim_uses_live_robot_zero_and_explicit_save(window):
    widget,backend=window
    assignments=copy.deepcopy(widget.config['joints']);assignments['fl_hip']['zero_deg']=121.5
    widget.on_telemetry({'armed':False,'setup':{'assignments':assignments}})
    widget.center_trim_dialog()
    before=list(backend.calls)
    assert widget.trim_offset.value()==1.5
    widget.trim_offset.setValue(2)
    assert backend.calls==before
    widget.save_center_trim()
    assert backend.calls[-1]==('servo_center',{'joint':'fl_hip','zero_deg':122.,'expected_zero_deg':121.5})
    widget.telemetry['armed']=True
    before=list(backend.calls);widget.save_center_trim();assert backend.calls==before


def test_center_trim_requires_live_status(window):
    widget,backend=window;widget.center_trim_dialog()
    before=list(backend.calls);widget.save_center_trim();assert backend.calls==before


def test_pairing_saved_after_connection_and_restored(app, tmp_path):
    from me193.controller.native import MissionControl
    from me193.controller.pairing import load_pairing
    config=json.loads((ROOT/'configs/robot.json').read_text())
    backend=FakeBackend()
    widget=MissionControl(backend,config,ROOT/'gaits',config_dir=tmp_path,preview=True)
    backend.host='robot.local';backend.port=19300;backend.token='remember-me'
    widget.on_completed('connect',{})
    assert load_pairing(tmp_path)['token']=='remember-me'
    assert 'remember-me' not in (tmp_path/'native.json').read_text() if (tmp_path/'native.json').exists() else True
    widget.close();widget.deleteLater();app.processEvents()
    from me193.controller.__main__ import startup_connection
    restored_backend=FakeBackend()
    restored_backend.host,restored_backend.port,restored_backend.token=startup_connection(tmp_path)
    restored=MissionControl(restored_backend,config,ROOT/'gaits',config_dir=tmp_path,preview=True)
    try:
        assert restored.ip.text()=='robot.local'
        assert restored.token.text()=='remember-me'
        restored.forget_token()
        assert not load_pairing(tmp_path) and not restored.token.text()
    finally:restored.close();restored.deleteLater();app.processEvents()


def test_ssh_pairing_confirmation_and_closed_dialog(window):
    widget,backend=window;widget.connected=False
    attempts=[]
    backend.pair_ssh=lambda *args: attempts.append(args) or True
    widget.ssh_pair_dialog()
    widget.ssh_host.setText('pi.local');widget.ssh_user.setText('maeve');widget.ssh_password.setText('ssh-secret')
    widget.start_ssh_pair()
    assert attempts[-1][-1] is None
    widget.on_completed('ssh_pair',{'host_key_required':True,'host':'pi.local','fingerprint':'SHA256:test'})
    assert widget.ssh_trust.isVisible()
    widget.start_ssh_pair('SHA256:test')
    assert attempts[-1][-1]=='SHA256:test'
    widget.on_completed('ssh_pair',{'host':'pi.local','token':'robot-secret'})
    assert widget.token.text()=='robot-secret'
    assert widget.ssh_panel is None
    assert ('connect',('pi.local',19300,'robot-secret')) in backend.calls
    widget.ssh_pair_dialog();widget.ssh_user.setText('maeve');widget.ssh_password.setText('secret')
    widget.start_ssh_pair();widget.ssh_panel.reject()
    widget.on_completed('ssh_pair',{'host':'other.local','token':'discard'})
    assert widget.token.text()=='robot-secret'


def test_demo_does_not_replace_saved_pairing(window,tmp_path):
    from me193.controller.pairing import save_pairing,load_pairing
    widget,backend=window
    save_pairing(tmp_path,'real.local',19300,'real-token')
    widget.config['_demo']=True;backend.token='demo-token'
    widget.on_completed('connect',{})
    assert load_pairing(tmp_path)['token']=='real-token'


def test_ssh_result_survives_udp_stop_generation(app,monkeypatch,tmp_path):
    from me193.controller import pairing
    started=threading.Event();release=threading.Event()
    def fetch(*args):
        started.set();release.wait(2)
        return {'host':'pi.local','token':'test'}
    monkeypatch.setattr(pairing,'fetch_token',fetch)
    backend=Backend();results=[]
    backend.completed.connect(lambda kind,result:results.append((kind,result)))
    try:
        assert backend.pair_ssh('pi.local','user','password',tmp_path)
        assert started.wait(1)
        with backend._lock:backend._generation+=1
        release.set()
        until(lambda:any(kind=='ssh_pair' for kind,result in results))
    finally:release.set();backend.shutdown()


def test_connection_refused_explains_robot_service_without_exposing_token(monkeypatch):
    from me193.controller.server import RobotClient
    client=RobotClient('pi.local',19300,'secret-token')
    def refused(*args):raise ConnectionRefusedError(111,'Connection refused')
    monkeypatch.setattr(client,'_command',refused)
    with pytest.raises(ConnectionError) as error:client.command('status')
    assert 'pi.local:19300' in str(error.value) and 'me193-robot.service' in str(error.value)
    assert 'secret-token' not in str(error.value)


def test_native_ui_switches_gait_over_udp_without_disarming(app,udp_robot,tmp_path):
    from me193.controller.native import MissionControl
    runtime,port=udp_robot
    # Preview disables heartbeats. Allow the three UDP round trips on slow Qt runners.
    runtime.config['watchdog_s']=10
    backend=Backend(port=port,token='native-test')
    config=json.loads((ROOT/'configs/robot.json').read_text())
    widget=MissionControl(backend,config,ROOT/'gaits',config_dir=tmp_path,preview=True)
    widget.timer.stop();widget.heartbeat.stop();widget.update_timer.stop()
    failures=[];backend.failed.connect(lambda kind,error:failures.append((kind,error)))
    try:
        backend.connect_robot('127.0.0.1',port,'native-test');until(lambda:backend.connected)
        backend.command('arm');until(lambda:widget.telemetry.get('armed'))
        candidate=copy.deepcopy(widget.gaits[0]);candidate['id']='ui-switch-test'
        widget.gaits.append(candidate);widget.gait_choice.addItem(candidate['name'],candidate['id'])
        widget.gait_choice.setCurrentIndex(widget.gait_choice.findData(candidate['id']))
        until(lambda:widget.pending_gait is None)
        assert not failures
        assert runtime.armed and runtime.gait_id==candidate['id']
        assert widget.telemetry['gait']==candidate['id']
        assert widget.inhibit and widget.gait_choice.isEnabled()
    finally:widget.close()


def test_servo_power_wait_is_distinct_from_wifi_disconnect(window):
    widget, backend = window
    widget.on_telemetry({'armed':False, 'bus_ready':False})
    assert widget.connected and 'servo power' in widget.tracking_warning.text()
    widget.on_telemetry({'armed':False, 'bus_ready':True})
    assert widget.connected and not widget.tracking_warning.text()
    assert not any(kind == 'arm' for kind, args in backend.calls)


def test_deck_reconnect_with_counter_behind_pi(app, udp_robot):
    runtime, port = udp_robot
    backend = Backend(port=port, token='native-test')
    errors = []
    backend.failed.connect(lambda kind, error: errors.append((kind, error)))
    try:
        assert backend.connect_robot('127.0.0.1', port, 'native-test')
        until(lambda: backend.connected)
        assert backend.command('arm')
        until(lambda: runtime.armed)
        # Earlier session on this address used nanoseconds instead of microseconds.
        runtime.sequence['127.0.0.1'] = time.time_ns()
        previous = backend.client
        assert backend.connect_robot('127.0.0.1', port, 'native-test')
        until(lambda: backend.connected or errors)
        assert not errors and backend.client is not previous
        assert not runtime.armed and not backend.client.telemetry['armed']
    finally:
        backend.shutdown()


def test_real_touch_release_and_focus_recovery(window,app):
    w,b=window
    w.active=True
    device=QTest.createTouchDevice()
    seq=QTest.touchEvent(w,device,False)
    pump=find_button(w,'X  Hold to pump')
    pos=pump.mapTo(w,pump.rect().center())
    seq.press(0,pos,w).commit()
    assert pump.isDown() and w.pump_source=='touch'
    seq.stationary(0).press(1,pos,w).commit()
    seq.release(0,pos,w).stationary(1).commit()
    assert not pump.isDown() and w.pump_source is None
    seq.release(1,pos,w).commit()
    seq.press(2,pos,w).commit()
    w.app_state(Qt.ApplicationInactive)
    assert not pump.isDown() and w.pump_source is None
    w.app_state(Qt.ApplicationActive)
    seq.release(2,pos,w).commit()
    for i in range(3,9):
        control=w.imu_button if i%2 else w.overlays[-1].findChildren(QPushButton)[0]
        pos=control.mapTo(w,control.rect().center())
        seq.press(i,pos,w).commit()
        seq.release(i,pos,w).commit()
        app.processEvents()
        assert len(w.overlays)==i%2


def test_imu_recalibrate_button(window):
    w,b=window
    w.on_telemetry(dict(imu=dict(state='ready',strength='low',roll_deg=0.,pitch_deg=0.)))
    w.imu_button.click()
    find_button(w,'Recalibrate').click()
    assert b.calls[-1]==('imu_recalibrate',{})


def test_live_sticks_do_not_drive_until_held(window):
    from me193.controller.theme import Pad
    w,b=window
    w.active=True
    w.preview=False
    w.on_telemetry(dict(gait_speed_scale=.63,turn_speed_scale=.75,pivot_id='pivot',gait_rate=0))
    class Controller:
        axes=(.12,-.6,.45,-.3)
        def poll(self):return self.axes,set(),True
    w.gamepad=Controller()
    w.tick()
    assert w.pages.widget(0).findChildren(Pad)==[w.move_pad]
    assert w.move_pad.live_axes==(0.,-.6,.45,-.3)
    assert w.touch_move==w.touch_arm==(0.,0.)
    assert w.stick_value.text()=='60%' and w.requested_value.text()=='37.8%'
    assert w.rate_value.text()=='0.0%'
    w.gamepad.axes=(-.8,-.25,0.,0.)
    w.tick()
    assert w.direction_label.text()=='Left' and w.requested_value.text()=='60.0%'
    assert not b.calls
    w.on_telemetry(dict(gait_speed_scale=.63,turn_speed_scale=.75,pivot_id='pivot',gait_rate=.3))
    assert w.rate_value.text()=='30.0%'
    w.on_connected(False)
    assert w.move_pad.live_axes==(0.,0.,0.,0.) and w.rate_value.text()=='—'


def test_shared_touch_pad_resets_on_switch(window):
    w,b=window
    w.move_pad.changed.emit(.2,-.8,True)
    assert w.touch_move==(.2,-.8)
    w.touch_mode.click()
    assert not w.held and w.touch_move==(0.,0.)
    w.move_pad.changed.emit(.5,-.2,True)
    assert w.touch_arm==(.5,-.2) and w.touch_move==(0.,0.)
    w.touch_mode.click()
    assert w.touch_arm==(0.,0.)


@pytest.mark.parametrize('turn',[False,True])
def test_custom_caps_keep_presets(window,turn):
    from me193.controller.theme import MaterialSlider
    w,b=window
    w.on_telemetry(dict(gait_speed_scale=.5,turn_speed_scale=.75))
    choice=w.turn_speed_choice if turn else w.speed_choice
    choice.click()
    panel=w.overlays[-1]
    slider=panel.findChild(MaterialSlider)
    assert (slider.minimum(),slider.maximum())==(5,100)
    for percent in [25,50,75,100]:
        find_button(panel,f'{percent}%').click()
        assert slider.value()==percent
    slider.setValue(62)
    find_button(panel,'+1%').click()
    find_button(panel,'Use cap').click()
    assert choice.currentData()==.63
    w.apply_speed()
    w.on_completed('stop_motion',{})
    assert b.calls[-1]==('gait_speed',dict(scale=.5 if turn else .63,turn_scale=.63 if turn else .75))


def test_sound_settings_saved_and_muted(window):
    from PySide6.QtWidgets import QSpinBox,QDoubleSpinBox,QCheckBox
    w,b=window
    w.audio_button.click()
    panel=w.overlays[-1]
    assert len(panel.findChildren(QCheckBox))==7
    assert len([x for x in panel.findChildren(QPushButton) if x.text()=='Test'])==5
    speed,turn,tilt=panel.findChildren(QSpinBox)
    delay,feedback=panel.findChildren(QDoubleSpinBox)
    assert (tilt.value(),delay.value(),feedback.value())==(20,.1,1.)
    delay.stepUp()
    feedback.setValue(2.5)
    turn.setValue(72)
    speed.setValue(61)
    tilt.setValue(18)
    find_button(panel,'Save').click()
    cfg=w.load('audio.json',{})
    assert cfg['bmw_pct']==61 and cfg['bmw_turn_pct']==72 and cfg['daf_deg']==18
    assert cfg['tilt_delay_s']==.2 and cfg['feedback_delay_s']==2.5
    w.audio_button.click()
    assert [v.value() for v in w.overlays[-1].findChildren(QDoubleSpinBox)]==[.2,2.5]
    find_button(w.overlays[-1],'Mute all').click()
    assert not w.audio.settings['enabled'] and not w.load('audio.json',{})['enabled']


def test_b_hold_and_live_notices(window):
    from unittest.mock import Mock,call
    w,b=window
    w.preview=False
    w.active=True
    m=w.audio.mixer=Mock()
    state=dict(armed=False,outputs=dict(valve=False,pump=False),gait_rate=0.)
    def report(**changes):
        state.update(changes)
        b.telemetry.emit(dict(state))
    report()
    report(armed=True)
    report(gait_rate=.5,outputs=dict(valve=True,pump=True))
    report()
    report(outputs=dict(valve=True,pump=False))
    report(outputs=dict(valve=False,pump=False))
    assert m.play.call_args_list==[call('armed'),call('engaged'),call('bmw'),call('released')]
    pad=w.gamepad=Mock()
    pad.poll.return_value=((0.,-1.,0.,0.),{'b','lb'},True)
    w.tick()
    assert b.calls[-1]==('manual',dict(forward=0,turn=0,arm_x=0,arm_y=0))
    m.play.assert_called_with('hold')
    pad.poll.return_value=((0.,-1.,0.,0.),{'lb'},True)
    w.tick()
    assert w.b_since is None and len(b.calls)==1
    pad.poll.return_value=((0.,-1.,0.,0.),{'b','lb'},True)
    w.tick()
    w.b_since-=.5
    w.tick()
    assert b.calls[-1][0]=='manual'
    w.b_since-=.5
    w.tick()
    w.tick()
    assert [k for k,_ in b.calls]==['manual','manual','estop']
    report(armed=False,estop=True)
    m.play.assert_called_with('estop')
    w.stop_button.click()
    assert b.calls[-1]==('estop',{}) and len(b.calls)==4


def test_connection_and_confirmed_stand_speech(window):
    from unittest.mock import Mock,call
    w,b=window
    w.active=True
    m=w.audio.mixer=Mock()
    w.on_connected(False)
    w.on_connected(True)
    w.on_connected(True)
    for k in ('trot_stand','startup','script','shutdown'):
        w.on_completed(k,{})
    assert m.play.call_args_list==[call(k) for k in ('disconnected','connected','trot_stand','startup','script','shutdown')]


def test_live_audio_panel_receives_tracking_and_tilt(window,monkeypatch):
    from unittest.mock import Mock,call
    w,b=window
    w.active=True
    m=w.audio.mixer=Mock()
    w.audio_button.click()
    now=[1.]
    monkeypatch.setattr(time,'monotonic',lambda:now[0])
    for now[0] in (1.,1.2,1.4):
        b.telemetry.emit(dict(armed=True,imu=dict(gravity_tilt_deg=26),tracking=dict(factor=.5,limiting_joint='fr_knee')))
    assert m.play.call_args_list==[call('limited',warning=True),call('daf',loop=True),call('unstable',warning=True)]
    w.overlays[-1].reject()


def test_set_arm_travel(window):
    from PySide6.QtWidgets import QSpinBox
    w,b=window
    w.set_page(3)
    w.on_telemetry(dict(armed=False,arm_limits_deg=dict(arm_l=[-30,40],arm_r=[-50,60])))
    find_button(w,'Arm travel').click()
    panel=w.overlays[-1]
    fields=panel.findChildren(QSpinBox)
    assert [f.value() for f in fields]==[-30,40,-50,60]
    find_button(panel,'Defaults').click()
    assert [f.value() for f in fields]==[-90,70,-90,90]
    fields[1].stepBy(-5)
    find_button(panel,'Save').click()
    assert b.calls[-1]==('arm_limits_deg',dict(arm_l=[-90,65],arm_r=[-90,90]))


def test_dance_sticks_and_release(window):
    w,b=window
    w.active=True
    w.preview=False
    w.set_page(2)
    w.on_telemetry(dict(armed=True,dance_ready=True))
    class Controller:
        buttons=set()
        def poll(self):return (.7,-.4,.5,.8),self.buttons,True
    w.gamepad=Controller()
    b.calls.clear()
    w.tick()
    assert not b.calls
    w.gamepad.buttons={'lb'}
    w.tick()
    assert b.calls==[('dance',dict(sway=.7,bow=.4,height=-.8))]
    w.gamepad.buttons=set()
    w.tick()
    assert b.calls[-1][0]=='manual' and not any(b.calls[-1][1].values())
    w.set_page(0)
    w.gamepad.buttons={'lb'}
    count=len(b.calls)
    w.last_drive=0
    w.tick()
    assert len(b.calls)==count


def test_r1_speaks_heading_once_without_driving(window):
    from unittest.mock import Mock
    w,backend=window
    w.preview=False
    w.active=w.connected=True
    w.audio.mixer=m=Mock()
    w.gamepad=pad=Mock()
    w.on_telemetry(dict(armed=False,imu=dict(heading_deg=270)))
    pad.poll.return_value=((0.,)*4,{'rb'},True)
    w.tick()
    w.tick()
    m.heading.assert_called_once_with(270)
    pad.poll.return_value=((0.,)*4,set(),True)
    w.tick()
    w.on_telemetry(dict(armed=False,imu={}))
    pad.poll.return_value=((0.,)*4,{'rb'},True)
    w.tick()
    m.play.assert_called_once_with('no_heading')
    assert not backend.calls

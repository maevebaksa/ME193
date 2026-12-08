"""Run the actual native CLI and its owned dry-run robot in isolated processes."""
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest
pytest.importorskip('PySide6')

ROOT=Path(__file__).resolve().parents[1]

SMOKE = r'''
import json, socket, sys, time
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication
from me193.controller import native
from me193.controller import __main__ as launcher

initial_setup='--setup' in sys.argv
state={'initial':False,'switched':False,'timeout':False,'errors':[]}
endpoint={}
children=[]
real_popen=launcher.subprocess.Popen
def tracked_popen(*args,**kwargs):
    process=real_popen(*args,**kwargs)
    children.append(process)
    return process
launcher.subprocess.Popen=tracked_popen
RealWindow=native.MissionControl
class ObservedWindow(RealWindow):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        endpoint.update(port=self.backend.port,token=self.backend.token)
        self.backend.telemetry.connect(self.observed)
        self.backend.failed.connect(lambda kind,error:state['errors'].append((kind,error)))
        QTimer.singleShot(10000,self.expired)
    def expired(self):
        if not state['switched']:state['timeout']=True
        QApplication.instance().quit()
    def observed(self,data):
        mode=bool(data.get('setup',{}).get('enabled'))
        if not state['initial']:
            if mode!=initial_setup:return
            state['initial']=True
            state['initial_gait_count']=len(data.get('gaits',[]))
            QTimer.singleShot(20,lambda:self.backend.switch_demo_mode(not initial_setup))
        elif mode!=initial_setup:
            state['switched']=True
            state['switched_gait_count']=len(data.get('gaits',[]))
            QTimer.singleShot(20,QApplication.instance().quit)
native.MissionControl=ObservedWindow
exit_code=launcher.main()
state['exit_code']=exit_code
state['child_count']=len(children)
state['all_children_reaped']=all(child.poll() is not None for child in children)
assert state['initial'] and state['switched'] and not state['timeout'],state
assert exit_code==0 and len(children)==2 and state['all_children_reaped'],state
# Check that the owned robot's UDP port was released after final teardown.
arguments=children[-1].args
port=int(arguments[arguments.index('--port')+1])
for attempt in range(30):
    try:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as check:
            check.bind(('127.0.0.1',port))
        break
    except OSError:
        if attempt==29:raise
        time.sleep(.1)
with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as check:
    check.connect(('127.0.0.1',port));check.settimeout(.2)
    check.send(json.dumps({'version':1,'id':'post-cleanup','seq':time.time_ns(),
        'type':'status','payload':{},'token':endpoint['token']}).encode())
    try:
        reply=check.recv(65535)
    except (socket.timeout,ConnectionRefusedError,ConnectionResetError):
        state['endpoint_stopped']=True
    else:raise AssertionError('Owned simulator still responds after shutdown')
print('LAUNCHER_SMOKE='+json.dumps(state))
'''

@pytest.mark.parametrize('setup',[False,True],ids=['drive_to_setup','setup_to_drive'])
@pytest.mark.parametrize('cad',[False,True],ids=['provisional','cad_clearance'])
def test_actual_native_launcher_connects_switches_and_cleans_owned_robot(tmp_path,setup,cad):
    env=dict(os.environ,QT_QPA_PLATFORM='offscreen',SDL_VIDEODRIVER='dummy',SDL_AUDIODRIVER='dummy')
    args=[sys.executable,'-c',SMOKE,'--demo','--state-dir',str(tmp_path)]
    if cad:args.extend(['--config','configs/robot-cad-clearance.json','--gaits','gaits/cad-clearance'])
    if setup:args.append('--setup')
    result=subprocess.run(args,cwd=ROOT,env=env,capture_output=True,text=True,timeout=20)
    assert result.returncode==0,result.stdout+'\n'+result.stderr
    output=next(line for line in result.stdout.splitlines() if line.startswith('LAUNCHER_SMOKE='))
    state=json.loads(output.split('=',1)[1])
    assert state['all_children_reaped'] and state['child_count']==2
    assert state['endpoint_stopped']
    assert not state['errors']
    drive_count=state['switched_gait_count'] if setup else state['initial_gait_count']
    setup_count=state['initial_gait_count'] if setup else state['switched_gait_count']
    assert drive_count>=1 and setup_count==0
    log=(tmp_path/'demo-robot.log').read_text()
    assert 'DRY RUN' in log and 'Traceback' not in log

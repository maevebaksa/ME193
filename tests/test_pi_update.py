"""Remote updater behavior without touching a Pi, SSH, or systemd."""
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

from scripts import update_pi_remote as remote
from me193.controller.pi_update import update_pi


@pytest.fixture
def installation(tmp_path,monkeypatch):
    repo=tmp_path/'ME193';(repo/'.venv/bin').mkdir(parents=True)
    (repo/'.venv/bin/python').touch()
    state=dict(origin='https://github.com/maevebaksa/ME193.git',dirty='',branch='main',ancestor=0,fail=None)
    calls=[]
    monkeypatch.setattr(remote.getpass,'getuser',lambda:'maeve')
    monkeypatch.setattr(remote.time,'sleep',lambda seconds:None)
    def run(args,cwd,phase,**kw):
        args=[str(a) for a in args];calls.append((args,kw));out='';code=0
        if state['fail']==phase:raise RuntimeError('simulated '+phase+' failure')
        if phase=='IMU driver check' and state.get('missing'):
            return SimpleNamespace(returncode=1,stderr='ImportError: missing LinuxIMU')
        if args[0]=='git':
            git=args[5:]
            if git==['rev-parse','--show-toplevel']:out=str(repo)
            elif git==['remote','get-url','origin']:out=state['origin']
            elif git==['branch','--show-current']:out=state['branch']
            elif git[:1]==['status']:out=state['dirty']
            elif git[:1]==['rev-parse']:out='a'*40
            elif git[:1]==['merge-base']:code=state['ancestor']
        elif args[:2]==['systemctl','cat']:out='# Managed by ME193 scripts/install-pi.sh'
        elif '--property=WorkingDirectory' in args:out=str(repo)
        elif '--property=User' in args:out='maeve'
        elif args[0]=='ss':out='UNCONN 0 0 0.0.0.0:19300 0.0.0.0:*'
        return SimpleNamespace(stdout=out,returncode=code)
    monkeypatch.setattr(remote,'run',run)
    return tmp_path,state,calls


def test_pi_update_orders_stop_install_restart_and_preserves_files(installation):
    home,state,calls=installation;messages=[]
    config=home/'ME193/configs/robot.local.json';config.parent.mkdir();config.write_text('calibration-sentinel')
    assert remote.update('secret',messages.append,home)['updated']
    commands=[args for args,kw in calls]
    stop=next(i for i,args in enumerate(commands) if 'stop' in args)
    install=next(i for i,args in enumerate(commands) if 'install' in args)
    restart=next(i for i,args in enumerate(commands) if 'restart' in args)
    assert stop<install<restart
    migration=next(i for i,args in enumerate(commands) if 'scripts.configure_forward120' in args)
    reload=next(i for i,args in enumerate(commands) if 'daemon-reload' in args)
    assert install<migration<reload<restart
    assert config.read_text()=='calibration-sentinel'
    assert all('secret' not in str(args) for args in commands)
    assert all(kw.get('password')=='secret' for args,kw in calls if args[0]=='sudo')
    assert not any('reset' in args or 'clean' in args for args in commands)


@pytest.mark.parametrize('key,value',[('origin','evil'),('dirty',' M runtime.py'),('branch','other'),('ancestor',1)])
def test_pi_preflight_failures_do_not_stop_service(installation,key,value):
    home,state,calls=installation;state[key]=value
    with pytest.raises(RuntimeError):remote.update('secret',lambda _:None,home)
    assert not any('stop' in args for args,kw in calls)


def test_failed_dependencies_leave_service_stopped(installation):
    home,state,calls=installation;state['fail']='Pi dependency installation'
    with pytest.raises(RuntimeError,match='left stopped'):remote.update('secret',lambda _:None,home)
    assert sum('stop' in args for args,kw in calls)==2
    assert not any('restart' in args for args,kw in calls)


def test_remote_runner_keeps_password_out_of_argv_and_errors(tmp_path,monkeypatch):
    def execute(args,**kw):
        assert 'private-password' not in args
        assert kw['input']=='private-password\n'
        return SimpleNamespace(returncode=1,stdout='private-password',stderr='private-password')
    monkeypatch.setattr(remote.subprocess,'run',execute)
    with pytest.raises(RuntimeError) as exc:
        remote.run(['sudo','-S','-v'],tmp_path,'Authentication',password='private-password')
    assert 'private-password' not in str(exc.value)


@pytest.fixture
def ssh(monkeypatch):
    state=SimpleNamespace(unknown=False,changed=False,closed=False,uploaded=b'',removed=False)
    class AuthenticationException(Exception):pass
    class BadHostKeyException(Exception):pass
    class Upload(io.BytesIO):
        def close(self):state.uploaded=self.getvalue();super().close()
    class SFTP:
        def get_channel(self):return SimpleNamespace(settimeout=lambda _:None)
        def normalize(self,path):return '/home/maeve'
        def open(self,path,mode):assert mode=='wx';return Upload()
        def chmod(self,path,mode):assert mode==0o600
        def remove(self,path):state.removed=True
        def close(self):pass
    class Client:
        def load_system_host_keys(self):pass
        def load_host_keys(self,path):pass
        def set_missing_host_key_policy(self,policy):self.policy=policy
        def connect(self,**kw):
            state.options=kw
            if state.changed:raise BadHostKeyException('secret')
            if state.unknown:self.policy.missing_host_key()
        def open_sftp(self):state.sftp=True;return SFTP()
        def exec_command(self,command,timeout):
            state.command=command;state.input=io.StringIO();state.input.channel=SimpleNamespace(shutdown_write=lambda:None)
            output=io.StringIO('{"progress":"Installing"}\n{"result":{"updated":true}}\n')
            output.channel=SimpleNamespace(recv_exit_status=lambda:0)
            return state.input,output,io.StringIO()
        def close(self):state.closed=True
    monkeypatch.setitem(sys.modules,'paramiko',SimpleNamespace(SSHClient=Client,RejectPolicy=object,
        AuthenticationException=AuthenticationException,BadHostKeyException=BadHostKeyException))
    return state


def test_controller_transfers_helper_but_password_only_in_stdin(tmp_path,ssh):
    result=update_pi('pi.local','maeve','private-password',tmp_path)
    assert result=={'host':'pi.local','updated':True}
    assert 'private-password' not in ssh.command
    assert b'private-password' not in ssh.uploaded
    assert 'private-password' in ssh.input.getvalue()
    assert ssh.closed and ssh.removed


@pytest.mark.parametrize('attribute',['unknown','changed'])
def test_untrusted_pi_never_receives_update_helper(tmp_path,ssh,attribute):
    setattr(ssh,attribute,True)
    with pytest.raises(RuntimeError):update_pi('pi.local','maeve','private-password',tmp_path)
    assert not ssh.uploaded and ssh.closed


@pytest.mark.parametrize('missing',[False,True])
def test_imu_setup_preserves_calibration(installation,missing):
    home,state,calls=installation
    state['missing']=missing
    repo=home/'ME193'
    path=repo/'configs/robot.local.json'
    path.parent.mkdir()
    imu=repo/'me193/robot/imu.py'
    imu.parent.mkdir(parents=True)
    imu.touch()
    original=dict(joints={'fl_hip':{'zero_deg':123}},foot_lift_mm={'fl':2},imu_level=True)
    path.write_text(json.dumps(original))
    if missing:
        with pytest.raises(RuntimeError,match='Update Pi.*missing LinuxIMU'):
            remote.update('secret',lambda _:None,home,imu_setup=True)
        assert not any('stop' in args for args,_ in calls)
        assert json.loads(path.read_text())==original
        return
    assert remote.update('secret',lambda _:None,home,imu_setup=True)['imu_setup']
    assert json.loads(path.read_text())==dict(original,imu_axes=[1,-2,-3],imu_level=False,imu_strength='low')
    assert not any('pip' in args for args,_ in calls)
    assert any('usermod' in args and 'i2c' in args for args,_ in calls)
    assert any('do_i2c' in args for args,_ in calls)
    assert not any('fetch' in args for args,_ in calls)
    state['fail']='Robot listener'
    path.write_text(json.dumps(original))
    with pytest.raises(RuntimeError,match='listener'):
        remote.update('secret',lambda _:None,home,imu_setup=True)
    assert json.loads(path.read_text())==original
    assert calls[-1][0][-2:]==['restart',remote.SERVICE]

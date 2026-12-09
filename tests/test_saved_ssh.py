import os
import stat
from me193.controller.pairing import save_ssh_credentials,load_ssh_credentials,forget_ssh_credentials
from test_native_controller import app,window


def test_saved_ssh_is_host_scoped_private_and_removable(tmp_path):
    save_ssh_credentials(tmp_path,'pi.local',22,'maeve','test-password')
    assert load_ssh_credentials(tmp_path,'pi.local',22)=={'username':'maeve','password':'test-password'}
    assert not load_ssh_credentials(tmp_path,'other.local',22)
    assert not load_ssh_credentials(tmp_path,'pi.local',2222)
    if os.name!='nt':assert stat.S_IMODE((tmp_path/'ssh-credentials.json').stat().st_mode)==0o600
    forget_ssh_credentials(tmp_path,'pi.local',22)
    assert not load_ssh_credentials(tmp_path,'pi.local',22)


def test_ssh_dialog_prefills_and_failed_login_does_not_save(window):
    widget,backend=window;widget.connected=False;widget.ip.setText('pi.local')
    save_ssh_credentials(widget.config_dir,'pi.local',22,'maeve','saved-password')
    widget.ssh_pair_dialog()
    assert widget.ssh_user.text()=='maeve' and widget.ssh_password.text()=='saved-password'
    widget.pending_ssh_credentials=('pi.local',22,'maeve','wrong-password')
    widget.on_failed('ssh_pair','Login failed')
    assert load_ssh_credentials(widget.config_dir,'pi.local')['password']=='saved-password'
    widget.forget_ssh_password()
    assert not load_ssh_credentials(widget.config_dir,'pi.local')


def test_success_remembers_pending_credentials(window):
    widget,_=window
    widget.pending_ssh_credentials=('pi.local',22,'maeve','new-password')
    widget.remember_ssh_credentials()
    assert load_ssh_credentials(widget.config_dir,'pi.local')['password']=='new-password'
    assert widget.pending_ssh_credentials is None

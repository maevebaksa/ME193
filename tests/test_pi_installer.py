"""Pure Pi installer tests: no apt, systemd, network, GPIO or serial access."""
import copy,json,re,shutil
from pathlib import Path
import pytest
from scripts.install_pi_config import prepare_config,ensure_environment,render_service,unit_quote,unit_path,MANAGED_MARKER
ROOT=Path(__file__).resolve().parents[1]

@pytest.fixture
def installation(tmp_path):
 repo=tmp_path/'Robot files';(repo/'configs').mkdir(parents=True)
 template=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text())
 (repo/'configs/robot-cad-clearance.json').write_text(json.dumps(template))
 shutil.copytree(ROOT/'gaits/cad-clearance',repo/'gaits/cad-clearance')
 return repo,repo/'configs/robot.local.json',template


def test_fresh_normal_configuration_and_idempotence(installation):
 repo,path,template=installation
 config=prepare_config(repo,path,['/dev/serial/by-id/usb-tested-adapter'])
 assert config['calibrated'] is True and config['gpio']['pump']==14 and config['gpio']['valve']==15
 assert config['serial_port']=='/dev/serial/by-id/usb-tested-adapter'
 assert config['joints']==template['joints'] and config['default_gait']==template['default_gait']
 before=path.read_bytes();assert prepare_config(repo,path,['/dev/other'])==config
 assert path.read_bytes()==before and not list(path.parent.glob('robot.local.json.backup-*'))


def test_existing_mapping_preserved_and_backup_precedes_authorized_changes(installation):
 repo,path,config=installation;config['joints']['fl_hip'].update(id=99,zero_deg=122,direction=-1,max_rad=.79)
 config.update(serial_port='/dev/serial/by-id/old-known-adapter',default_gait='my-existing-gait')
 path.write_text(json.dumps(config));original=path.read_bytes();expected=copy.deepcopy(config)
 expected['calibrated']=True;expected['gpio'].update(pump=14,valve=15)
 assert prepare_config(repo,path,['/dev/unrelated1','/dev/unrelated2'])==expected
 backups=list(path.parent.glob('robot.local.json.backup-*'));assert len(backups)==1 and backups[0].read_bytes()==original
 before=path.read_bytes();prepare_config(repo,path);assert path.read_bytes()==before and len(list(path.parent.glob('robot.local.json.backup-*')))==1

@pytest.mark.parametrize('device',['/dev/serial0','/dev/serial1','/dev/ttyAMA0','/dev/ttyAMA10','/dev/ttyS1','not-a-device'])
def test_gpio_uart_or_invalid_serial_rejected_without_overwrite(installation,device):
 repo,path,config=installation;config['serial_port']=device;path.write_text(json.dumps(config));before=path.read_bytes()
 with pytest.raises(ValueError):prepare_config(repo,path)
 assert path.read_bytes()==before and not list(path.parent.glob('*.backup-*'))

@pytest.mark.parametrize('model',['me193-cad-v1','me193-cad-passive-v2','me193-cad-bracket-v3'])
def test_retired_model_not_silently_relabeled(installation,model):
 repo,path,config=installation;config['model_id']=model;path.write_text(json.dumps(config));before=path.read_bytes()
 with pytest.raises(ValueError,match='retired'):prepare_config(repo,path)
 assert path.read_bytes()==before


def test_ambiguous_usb_adapter_does_not_create_config(installation):
 repo,path,_=installation
 with pytest.raises(ValueError,match='Multiple'):prepare_config(repo,path,['/dev/serial/by-id/a','/dev/serial/by-id/b'])
 assert not path.exists()


def test_invalid_existing_joint_mapping_not_persisted(installation):
 repo,path,config=installation;config['joints']['fl_hip']['zero_deg']=0;path.write_text(json.dumps(config));before=path.read_bytes()
 with pytest.raises(ValueError):prepare_config(repo,path)
 assert path.read_bytes()==before


def test_token_creation_and_repeat_preserve_secret_and_other_settings(tmp_path,capsys):
 path=tmp_path/'private/environment';assert ensure_environment(path)
 original=path.read_bytes();token=re.search(rb'ME193_TOKEN=([0-9a-f]{64})',original).group(1)
 assert not ensure_environment(path) and path.read_bytes()==original
 assert token.decode()not in capsys.readouterr().out
 path.write_text('OTHER_SETTING="keep this"\n'+original.decode())
 before=path.read_bytes();assert not ensure_environment(path)and path.read_bytes()==before


def test_missing_token_adds_once_and_backs_up_existing_environment(tmp_path):
 path=tmp_path/'environment';path.write_text('OTHER=yes\n');before=path.read_bytes()
 assert ensure_environment(path)
 assert path.read_text().startswith('OTHER=yes\nME193_TOKEN=')
 assert list(tmp_path.glob('environment.backup-*'))[0].read_bytes()==before

@pytest.mark.parametrize('text',['ME193_TOKEN=\n','ME193_TOKEN=""\n','ME193_TOKEN=a\nME193_TOKEN=b\n'])
def test_invalid_existing_token_never_replaced(tmp_path,text):
 path=tmp_path/'environment';path.write_text(text)
 with pytest.raises(ValueError):ensure_environment(path)
 assert path.read_text()==text


def test_service_is_nonroot_normal_hardware_disarmed_and_quoted(tmp_path):
 text=render_service(tmp_path/'robot $x% name',tmp_path/'home space','maeve')
 assert MANAGED_MARKER in text and 'User=maeve' in text and 'WantedBy=multi-user.target' in text
 assert '"--hardware"'in text and '--setup'not in text and '--demo'not in text
 assert 'KillSignal=SIGINT'in text and 'SupplementaryGroups=dialout gpio'in text
 assert '$$x%% name'in text and 'EnvironmentFile='in text and 'UMask=0077'in text
 assert 'enable_torque'not in text and 'gait_play'not in text


def test_service_path_directives_are_raw_not_shell_quoted(tmp_path):
 repo=tmp_path/'robot $x% name';home=tmp_path/'home space'
 lines=render_service(repo,home,'maeve').splitlines()
 assert 'WorkingDirectory='+str(repo).replace('%','%%') in lines
 assert 'EnvironmentFile='+str(home/'.config/me193/environment') in lines
 assert not any(line.startswith(('WorkingDirectory="','EnvironmentFile="')) for line in lines)
 assert any(line.startswith('ExecStart="') for line in lines)
 exec_line=next(line for line in lines if line.startswith('ExecStart='))
 assert exec_line.startswith('ExecStart='+unit_quote(repo/'.venv/bin/python'))
 assert '$$x%% name' in exec_line  # Non-executable arguments still escape $.
 assert any(line.startswith('Environment="HOME=') for line in lines)


def test_raw_path_only_escapes_systemd_specifiers():
 assert unit_path('/home/robot $x% space')=='/home/robot $x%% space'
 assert unit_path('/home/a"b')=='/home/a"b'
 with pytest.raises(ValueError):unit_path('/home/a\nExecStart=evil')
 with pytest.raises(ValueError):unit_path('/home/trailing ')

@pytest.mark.parametrize('user',['root','bad\nExecStart=evil','bad user'])
def test_invalid_service_user_rejected(tmp_path,user):
 with pytest.raises(ValueError):render_service(tmp_path,tmp_path,user)


def test_unit_quote_escapes_specifiers_quotes_backslashes_and_environment():
 assert unit_quote('a%"$x\\b',True)=='"a%%\\"$$x\\\\b"'
 with pytest.raises(ValueError):unit_quote('path\nExecStart=evil')

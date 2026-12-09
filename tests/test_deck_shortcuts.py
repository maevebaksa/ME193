"""Home-local Deck shortcuts, with no Steam, GUI, network or hardware access."""
import json,os,shlex
from pathlib import Path
import pytest
from scripts.install_deck_shortcuts import install_shortcuts,desktop_exec,checked_path


def decode_exec(value):
 # Desktop string escaping precedes Exec quoted-token parsing. The generated
 # format deliberately quotes every argument and uses no shell evaluation.
 first=[];i=0
 while i<len(value):
  if value[i]=='\\':
   i+=1;assert value[i]=='\\';first.append('\\')
  else:first.append(value[i])
  i+=1
 text=''.join(first);result=[];i=0
 while i<len(text):
  while i<len(text)and text[i]==' ':i+=1
  if i==len(text):break
  assert text[i]=='"';i+=1;token=[]
  while text[i]!='"':
   if text[i]=='\\':i+=1
   token.append(text[i]);i+=1
  i+=1;result.append(''.join(token).replace('%%','%'))
 return result

@pytest.fixture
def installation(tmp_path):
 home=tmp_path/'home $user% spaces';repo=home/'Robot files $local%'
 (repo/'.venv-deck/bin').mkdir(parents=True);(repo/'.venv-deck/bin/python').write_text('placeholder')
 (repo/'configs').mkdir();(repo/'configs/robot-cad-clearance.json').write_text('{}')
 (repo/'gaits/cad-clearance').mkdir(parents=True)
 sentinels={home/'.config/me193-hardware/native.json':'{"saved_ip":"robot.local","token":"keep"}',home/'.local/share/applications/other.desktop':'other app',home/'.local/share/Steam/userdata/123/config/shortcuts.vdf':'steam unchanged'}
 for p,value in sentinels.items():p.parent.mkdir(parents=True,exist_ok=True);p.write_text(value)
 return home,repo,sentinels


def test_launcher_is_direct_native_fullscreen_and_exec_safe(installation):
 home,repo,sentinels=installation;paths=install_shortcuts(repo,home)
 entry=paths['desktop'].read_text();line=next(x[5:]for x in entry.splitlines()if x.startswith('Exec='))
 assert decode_exec(line)==['/usr/bin/bash',str(paths['launcher'])]
 shell=paths['launcher'].read_text();command=next(x[5:]for x in shell.splitlines()if x.startswith('exec ')and not x.startswith('exec >>'))
 args=shlex.split(command)
 assert args==[str(repo/'.venv-deck/bin/python'),'-m','me193.controller','--fullscreen','--config',str(repo/'configs/robot-cad-clearance.json'),'--gaits',str(repo/'gaits/cad-clearance'),'--state-dir',str(home/'.config/me193-hardware'),'$@']
 assert '--demo'not in args and '--setup'not in args and '--hardware'not in args
 assert 'Terminal=false'in entry and 'Categories=Game;Utility;'in entry
 for p,value in sentinels.items():assert p.read_text()==value
 if os.name!='nt':assert paths['launcher'].stat().st_mode&0o777==0o755


def test_reinstall_updates_only_three_owned_artifacts_and_preserves_preferences(installation):
 home,repo,sentinels=installation;paths=install_shortcuts(repo,home)
 before={p:p.read_bytes()for p in home.rglob('*')if p.is_file()}
 assert install_shortcuts(repo,home)==paths
 assert {p:p.read_bytes()for p in home.rglob('*')if p.is_file()}==before
 paths['launcher'].write_text('old launcher payload')
 install_shortcuts(repo,home)
 assert paths['launcher'].read_bytes()==before[paths['launcher']]
 for p,value in sentinels.items():assert p.read_text()==value

@pytest.mark.parametrize('arguments',[
 ['/usr/bin/bash','/home/deck/a b%f/$HOME/quote"back\\tick`'],
 ['spaces and single\' quote','%u %% %F','dollar$(echo nope)','semi; amp& pipe|'],
])
def test_desktop_exec_roundtrip_reserved_characters_without_field_or_shell_expansion(arguments):
 assert decode_exec(desktop_exec(arguments))==arguments

@pytest.mark.parametrize('value',['relative/path','bad\npath','bad\tpath'])
def test_unsafe_paths_rejected(value):
 with pytest.raises(ValueError):checked_path(value)


def test_missing_environment_rejected_before_any_shortcuts_written(installation):
 home,repo,sentinels=installation;(repo/'.venv-deck/bin/python').unlink()
 with pytest.raises(ValueError):install_shortcuts(repo,home)
 assert not(home/'.local/share/me193').exists()
 for p,value in sentinels.items():assert p.read_text()==value


def test_checkout_outside_home_rejected_without_writes(installation,tmp_path):
 home,repo,sentinels=installation
 with pytest.raises(ValueError,match='inside'):install_shortcuts(repo,tmp_path/'different-home')
 assert not(tmp_path/'different-home/.local').exists()

@pytest.mark.parametrize('escape',['directory','file'])
def test_linked_destination_cannot_overwrite_other_locations(installation,tmp_path,escape):
 home,repo,sentinels=installation
 other=tmp_path/'external' if escape=='directory' else home/'other-file'
 if escape=='directory':
  other.mkdir();link=home/'.local/share/me193';target_is_directory=True
 else:
  other.write_text('keep unrelated data');link=home/'.local/share/me193/launch-robot.sh';link.parent.mkdir(parents=True);target_is_directory=False
 try:link.symlink_to(other,target_is_directory=target_is_directory)
 except OSError:pytest.skip('Host does not permit creating symlinks; Linux CI exercises this test')
 with pytest.raises(ValueError):install_shortcuts(repo,home)
 if escape=='directory':assert not list(other.iterdir())
 else:assert other.read_text()=='keep unrelated data'
 for p,value in sentinels.items():assert p.read_text()==value


def test_resolved_destination_escape_is_rejected_on_all_hosts(installation,tmp_path,monkeypatch):
 home,repo,sentinels=installation;target=home/'.local/share/me193';original=Path.resolve
 def resolve(p,*args,**kwargs):return tmp_path/'external' if p==target else original(p,*args,**kwargs)
 monkeypatch.setattr(Path,'resolve',resolve)
 with pytest.raises(ValueError,match='outside'):install_shortcuts(repo,home)
 assert not target.exists()


def test_linked_file_guard_rejects_before_any_write_on_all_hosts(installation,monkeypatch):
 home,repo,sentinels=installation;target=home/'.local/share/me193/launch-robot.sh';original=Path.is_symlink
 monkeypatch.setattr(Path,'is_symlink',lambda p:True if p==target else original(p))
 with pytest.raises(ValueError,match='linked'):install_shortcuts(repo,home)
 assert not target.parent.exists()

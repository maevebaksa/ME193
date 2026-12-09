"""Updater boundaries without downloading or changing the installed checkout."""
from pathlib import Path
from types import SimpleNamespace

import pytest

from me193.controller import app_update


@pytest.fixture
def installed(tmp_path, monkeypatch):
    repo = tmp_path / 'ME193'
    repo.mkdir()
    (repo / 'pyproject.toml').write_text('[project]\nname="example"\n')
    monkeypatch.setattr(app_update.sys, 'prefix', str(repo / '.venv-deck'))
    monkeypatch.setattr(app_update.sys, 'base_prefix', '/system-python')
    monkeypatch.setattr(app_update.sys, 'executable', str(repo / '.venv-deck/bin/python'))
    monkeypatch.setattr(app_update.sys, 'platform', 'linux')
    monkeypatch.setattr(app_update.Path, 'home', classmethod(lambda cls: tmp_path))
    state = dict(root=str(repo), origin='https://github.com/maevebaksa/ME193.git',
                 branch='main', dirty='', previous='a' * 40, latest='b' * 40,
                 ancestor=0, fail=None)
    calls=[]
    def run(args, cwd, **kwargs):
        args=[str(a) for a in args];calls.append((args,kwargs))
        if state['fail'] and state['fail'] in args:
            raise RuntimeError('Simulated failure')
        stdout='';returncode=0
        if args[0]=='git':
            args=args[5:]
            if args==['rev-parse','--show-toplevel']:stdout=state['root']
            elif args==['remote','get-url','origin']:stdout=state['origin']
            elif args==['branch','--show-current']:stdout=state['branch']
            elif args[:1]==['status']:stdout=state['dirty']
            elif args==['rev-parse','HEAD']:stdout=state['previous']
            elif args==['rev-parse','refs/remotes/origin/main']:stdout=state['latest']
            elif args[:1]==['merge-base']:returncode=state['ancestor']
        return SimpleNamespace(stdout=stdout,returncode=returncode)
    monkeypatch.setattr(app_update,'_run',run)
    return repo,state,calls


def test_updates_same_environment_dependencies_and_shortcuts(installed):
    repo,state,calls=installed;messages=[]
    result=app_update.update_application(repo,messages.append)
    assert result=={'updated':True,'revision':state['latest']}
    commands=[args for args,kwargs in calls]
    assert [app_update.sys.executable,'-m','pip','install','-e',str(repo)+'[controller]'] in commands
    assert any('merge' in args and '--ff-only' in args for args in commands)
    assert any(str(repo/'scripts/install_deck_shortcuts.py') in args for args in commands)
    assert not any('reset' in args or 'clean' in args for args in commands)
    assert messages[-1]=='Update complete. Restarting the controller...'


@pytest.mark.parametrize('key,value',[
    ('origin','https://github.com/other/ME193.git'),('branch','feature'),
    ('dirty',' M me193/controller/native.py'),('ancestor',1),
])
def test_protects_local_files_and_untrusted_sources(installed,key,value):
    repo,state,calls=installed;state[key]=value
    with pytest.raises(RuntimeError):app_update.update_application(repo)
    assert not any('merge' in args or 'install' in args for args,kwargs in calls)


def test_current_source_still_repairs_dependencies(installed):
    repo,state,calls=installed;state['latest']=state['previous']
    assert app_update.update_application(repo)['updated'] is False
    assert any('install' in args for args,kwargs in calls)


def test_dependency_failure_never_claims_success_or_refreshes_launcher(installed):
    repo,state,calls=installed;state['fail']='install';messages=[]
    with pytest.raises(RuntimeError):app_update.update_application(repo,messages.append)
    assert not any('Update complete' in message for message in messages)
    assert not any(str(repo/'scripts/install_deck_shortcuts.py') in args for args,kwargs in calls)


def test_uses_deck_uv_with_exact_current_interpreter(installed,tmp_path):
    repo,state,calls=installed
    uv=tmp_path/'.local/share/me193-tools/uv';uv.parent.mkdir(parents=True);uv.write_text('placeholder');uv.chmod(0o755)
    app_update.update_application(repo)
    assert any(args[:5]==[str(uv),'pip','install','--python',app_update.sys.executable] for args,kwargs in calls)


def test_subprocess_does_not_expose_tool_errors(tmp_path,monkeypatch):
    def fail(*args,**kwargs):
        assert kwargs['env']['GIT_TERMINAL_PROMPT']=='0'
        assert 'UV_PYTHON_PREFERENCE' not in kwargs['env']
        return SimpleNamespace(returncode=1,stdout='secret token',stderr='password')
    monkeypatch.setenv('UV_PYTHON_PREFERENCE','only-managed')
    monkeypatch.setattr(app_update.subprocess,'run',fail)
    with pytest.raises(RuntimeError) as error:app_update._run(['git'],tmp_path)
    assert 'secret' not in str(error.value) and 'password' not in str(error.value)


def test_refuses_system_python_before_mutation(installed,monkeypatch):
    repo,state,calls=installed
    monkeypatch.setattr(app_update.sys,'prefix',app_update.sys.base_prefix)
    with pytest.raises(RuntimeError,match='virtual environment'):app_update.update_application(repo)
    assert not calls

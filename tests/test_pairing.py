import base64
import hashlib
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

from me193.controller.pairing import save_pairing, load_pairing, forget_pairing, fetch_token, _parse_token


def test_saved_pairing_roundtrip_private_and_forget(tmp_path):
    save_pairing(tmp_path, 'pi.local', 19300, 'secret')
    assert load_pairing(tmp_path) == dict(host='pi.local', port=19300, token='secret')
    if os.name == 'posix':
        assert (tmp_path/'pairing.json').stat().st_mode & 0o777 == 0o600
    save_pairing(tmp_path, 'new.local', 19301, 'replacement')
    assert load_pairing(tmp_path)['token'] == 'replacement'
    assert list(tmp_path.iterdir()) == [tmp_path/'pairing.json']
    forget_pairing(tmp_path)
    forget_pairing(tmp_path)
    assert load_pairing(tmp_path) == {}


@pytest.mark.parametrize('contents', ['broken', '[]', '{}', '{"host":"pi","port":true,"token":"x"}'])
def test_bad_saved_file_is_ignored(tmp_path, contents):
    (tmp_path/'pairing.json').write_text(contents, encoding='utf-8')
    assert load_pairing(tmp_path) == {}


@pytest.mark.parametrize('contents', ['', 'ME193_TOKEN=', 'ME193_TOKEN=x\nME193_TOKEN=y'])
def test_token_parser_rejects_missing_empty_or_duplicate(contents):
    with pytest.raises(ValueError):
        _parse_token(contents)


def test_token_parser_accepts_quoted_and_plain():
    assert _parse_token('# comment\nME193_TOKEN="abc123"\n') == 'abc123'
    assert _parse_token('ME193_TOKEN=abc123\n') == 'abc123'


@pytest.fixture
def ssh(monkeypatch):
    state = SimpleNamespace(authenticated=False, closed=False, known=False,
                            changed=False, bad_password=False, contents=b'ME193_TOKEN=robot-secret\n')
    class Keys(dict):
        def add(self, hostname, kind, key):
            self[hostname] = {kind:key}
    key = SimpleNamespace(asbytes=lambda:b'host-key', get_name=lambda:'ssh-ed25519',
                          get_base64=lambda:base64.b64encode(b'host-key').decode())
    class BadHostKeyException(Exception): pass
    class AuthenticationException(Exception): pass
    class Client:
        def __init__(self): self.keys = Keys()
        def load_system_host_keys(self): pass
        def load_host_keys(self, path):
            assert Path(path).exists()
        def set_missing_host_key_policy(self, policy): self.policy = policy
        def get_host_keys(self): return self.keys
        def connect(self, **kwargs):
            state.connect_options = kwargs
            if state.changed: raise BadHostKeyException('private text')
            if not state.known: self.policy.missing_host_key(self, 'pi.local', key)
            if state.bad_password: raise AuthenticationException('private text')
            state.authenticated = True
        def exec_command(self, command, timeout):
            state.command = command
            return SimpleNamespace(close=lambda:None), SimpleNamespace(
                read=lambda count:state.contents[:count],
                channel=SimpleNamespace(recv_exit_status=lambda:0)), None
        def close(self): state.closed = True
    monkeypatch.setitem(sys.modules, 'paramiko', SimpleNamespace(SSHClient=Client,
        MissingHostKeyPolicy=object, BadHostKeyException=BadHostKeyException,
        AuthenticationException=AuthenticationException))
    return state


def test_unknown_host_requires_confirmation_before_password_auth(tmp_path, ssh):
    response = fetch_token('pi.local', 'maeve', 'ssh-password', tmp_path)
    assert response['host_key_required']
    assert response['fingerprint'] == 'SHA256:' + base64.b64encode(hashlib.sha256(b'host-key').digest()).decode().rstrip('=')
    assert not ssh.authenticated
    assert ssh.closed
    assert list(tmp_path.iterdir()) == []
    result = fetch_token('pi.local', 'maeve', 'ssh-password', tmp_path,
                         trusted_fingerprint=response['fingerprint'])
    assert result == {'host':'pi.local', 'token':'robot-secret'}
    assert ssh.authenticated
    assert ssh.command == 'cat ~/.config/me193/environment'
    assert not ssh.connect_options['allow_agent'] and not ssh.connect_options['look_for_keys']
    assert 'ssh-password' not in (tmp_path/'ssh_known_hosts').read_text()
    assert not (tmp_path/'pairing.json').exists()


def test_changed_key_rejected_without_password_auth(tmp_path, ssh):
    ssh.changed = True
    with pytest.raises(RuntimeError, match='host key has changed'):
        fetch_token('pi.local','maeve','ssh-password',tmp_path,trusted_fingerprint='anything')
    assert not ssh.authenticated and ssh.closed


def test_password_error_is_sanitized(tmp_path, ssh):
    ssh.known = True
    ssh.bad_password = True
    with pytest.raises(RuntimeError, match='SSH login failed') as error:
        fetch_token('pi.local','maeve','ssh-password',tmp_path)
    assert 'private text' not in str(error.value)
    assert list(tmp_path.iterdir()) == []

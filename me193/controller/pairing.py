"""Local pairing credentials and password-based SSH token retrieval."""
from __future__ import annotations

import base64
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile


def _private_write(path, contents):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(prefix='.' + path.name, dir=path.parent)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as handle:
            handle.write(contents)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(name, path)
    finally:
        if os.path.exists(name):
            os.unlink(name)


def save_pairing(state_dir, host, port, token):
    host, token, port = str(host).strip(), str(token).strip(), int(port)
    if not host or not token or not 1 <= port <= 65535:
        raise ValueError('Enter a robot address, valid UDP port, and pairing token.')
    _private_write(Path(state_dir) / 'pairing.json',
                   json.dumps({'host': host, 'port': port, 'token': token}, indent=2))


def load_pairing(state_dir):
    try:
        value = json.loads((Path(state_dir) / 'pairing.json').read_text(encoding='utf-8'))
        if (isinstance(value, dict) and isinstance(value.get('host'), str)
                and value['host'].strip() and isinstance(value.get('token'), str)
                and value['token'].strip() and type(value.get('port')) is int
                and 1 <= value['port'] <= 65535):
            return {key: value[key] for key in ('host', 'port', 'token')}
    except (OSError, ValueError):
        pass
    return {}


def forget_pairing(state_dir):
    (Path(state_dir) / 'pairing.json').unlink(missing_ok=True)


def _ssh_credentials(state_dir):
    try:
        value=json.loads((Path(state_dir)/'ssh-credentials.json').read_text(encoding='utf-8'))
        return value if isinstance(value,dict) else {}
    except (OSError,ValueError):return {}


def load_ssh_credentials(state_dir,host,port=22):
    entry=_ssh_credentials(state_dir).get(json.dumps([host.strip(),int(port)]),{})
    if isinstance(entry,dict) and all(isinstance(entry.get(k),str) for k in ('username','password')):
        return entry
    return {}


def save_ssh_credentials(state_dir,host,port,username,password):
    data=_ssh_credentials(state_dir)
    data[json.dumps([host.strip(),int(port)])]={'username':username,'password':password}
    _private_write(Path(state_dir)/'ssh-credentials.json',json.dumps(data))


def forget_ssh_credentials(state_dir,host,port=22):
    data=_ssh_credentials(state_dir)
    data.pop(json.dumps([host.strip(),int(port)]),None)
    _private_write(Path(state_dir)/'ssh-credentials.json',json.dumps(data))


def _parse_token(contents):
    values = re.findall(r'^\s*ME193_TOKEN\s*=(.*)$', contents, re.MULTILINE)
    if len(values) != 1:
        raise ValueError('The Pi token file must contain exactly one ME193_TOKEN.')
    token = values[0].strip()
    if len(token) >= 2 and token[0] in "\"'" and token[-1] == token[0]:
        token = token[1:-1]
    if not token or any(ord(c) < 32 for c in token):
        raise ValueError('The Pi token file contains an empty or invalid token.')
    return token


def fetch_token(host, username, password, state_dir, ssh_port=22, trusted_fingerprint=None):
    """Fetch a token, or return a host-key confirmation request before authentication.

    The caller must explicitly confirm the returned SHA256 fingerprint and repeat
    with trusted_fingerprint. Passwords are neither saved nor included in errors.
    """
    try:
        import paramiko
    except ImportError:
        raise RuntimeError('SSH pairing needs the updated controller dependencies. Run the Deck installer again.') from None
    host, username = str(host).strip(), str(username).strip()
    ssh_port = int(ssh_port)
    if not host or not username or not 1 <= ssh_port <= 65535:
        raise ValueError('Enter the Pi address, SSH username, and valid SSH port.')
    known_hosts = Path(state_dir) / 'ssh_known_hosts'
    request = {}
    accepted = []

    class ConfirmationNeeded(Exception):
        pass

    class ConfirmHostKey(paramiko.MissingHostKeyPolicy):
        def missing_host_key(self, client, hostname, key):
            fingerprint = 'SHA256:' + base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip('=')
            if trusted_fingerprint != fingerprint:
                request.update(host_key_required=True, fingerprint=fingerprint,
                               host=host, username=username, ssh_port=ssh_port)
                raise ConfirmationNeeded()
            client.get_host_keys().add(hostname, key.get_name(), key)
            accepted.append(True)

    client = paramiko.SSHClient()
    try:
        client.load_system_host_keys()
        if known_hosts.exists():
            client.load_host_keys(str(known_hosts))
        client.set_missing_host_key_policy(ConfirmHostKey())
        client.connect(hostname=host, port=ssh_port, username=username, password=password,
                       allow_agent=False, look_for_keys=False, timeout=10,
                       auth_timeout=10, banner_timeout=10)
        if accepted:
            lines = []
            for hostname, keys in client.get_host_keys().items():
                for kind, key in keys.items():
                    lines.append(f'{hostname} {kind} {key.get_base64()}\n')
            _private_write(known_hosts, ''.join(lines))
        stdin, stdout, stderr = client.exec_command('cat ~/.config/me193/environment', timeout=10)
        stdin.close()
        contents = stdout.read(65537)
        if len(contents) > 65536:
            raise ValueError('The Pi token file is unexpectedly large.')
        if stdout.channel.recv_exit_status() != 0:
            raise ValueError('Cannot read the Pi token file. Use the SSH account that installed the robot software.')
        try:
            text = contents.decode('utf-8')
        except UnicodeDecodeError:
            raise ValueError('The Pi token file is not valid UTF-8 text.') from None
        return {'host': host, 'token': _parse_token(text)}
    except ConfirmationNeeded:
        return request
    except paramiko.BadHostKeyException:
        raise RuntimeError('The Pi SSH host key has changed. Verify the Pi identity before pairing again.') from None
    except paramiko.AuthenticationException:
        raise RuntimeError('SSH login failed. Check the Pi username and password.') from None
    except ValueError:
        raise
    except Exception:
        raise RuntimeError('SSH pairing failed. Check the Pi address, Wi-Fi, and that SSH is enabled.') from None
    finally:
        client.close()

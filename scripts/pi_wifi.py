"""Root-owned NetworkManager fallback service and SSH request handler."""
import hashlib
import json
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import tempfile
import time
import uuid

PROFILES = Path('/etc/NetworkManager/system-connections')
STATE = Path('/var/lib/me193-wifi')
REQUEST = Path('/run/me193-wifi/join')
GRACE = 25
HOTSPOT_RETRY = 60
AP = 'ME193-direct'
DEVICE = 'wlan0'


def write_private(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False, mode='w') as f:
        f.write(data)
    os.replace(f.name, path)


def nm(*args):
    result = subprocess.run(['nmcli', '-w', '30', *args], capture_output=True,
                            text=True, timeout=35, env=dict(os.environ, LC_ALL='C'))
    if result.returncode:
        raise RuntimeError('NetworkManager failed during ' + ' '.join(args[:2]))
    return result.stdout.strip()


def credentials():
    path = STATE / 'hotspot'
    if not path.exists():
        write_private(path, json.dumps(dict(ssid='ME193-' + secrets.token_hex(3),
                                            key=secrets.token_hex(8))))
    return json.loads(path.read_text())


def validate(ssid, key):
    if not 1 <= len(ssid.encode()) <= 32 or not 8 <= len(key.encode()) <= 63:
        raise ValueError('Enter a 1–32 byte SSID and an 8–63 byte WPA2 passphrase.')
    if any(c in ssid + key for c in '\r\n\0'):
        raise ValueError('Invalid Wi-Fi credentials.')


def profile(name, ssid, key, ap=False):
    validate(ssid, key)
    # Byte-list encoding keeps arbitrary SSID punctuation out of keyfile syntax.
    encoded = ''.join(f'{b};' for b in ssid.encode())
    psk = hashlib.pbkdf2_hmac('sha1', key.encode(), ssid.encode(), 4096, 32).hex()
    uid = uuid.uuid5(uuid.NAMESPACE_DNS, name)
    mode = 'mode=ap\nband=bg' if ap else 'mode=infrastructure'
    ip = 'method=shared\naddress1=10.42.0.1/24' if ap else 'method=auto\nmay-fail=false'
    return f"""[connection]
id={name}
uuid={uid}
type=wifi
interface-name={DEVICE}
autoconnect=false

[wifi]
ssid={encoded}
{mode}

[wifi-security]
key-mgmt=wpa-psk
psk={psk}

[ipv4]
{ip}

[ipv6]
method=disabled
"""


def load(name, **kwargs):
    path = PROFILES / (name + '.nmconnection')
    write_private(path, profile(name, **kwargs))
    nm('connection', 'load', str(path))


def activate(name):
    nm('connection', 'up', 'id', name, 'ifname', DEVICE)


def hotspot_idle():
    """Only interrupt the AP if the driver confirms that no station is associated."""
    try:
        result = subprocess.run(['iw', 'dev', DEVICE, 'station', 'dump'],
                                capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return False
    # Unknown driver state is not permission to interrupt the controller.
    return result.returncode == 0 and not result.stdout.strip()


def leave_hotspot():
    if nm('-g', 'GENERAL.CONNECTION', 'device', 'show', DEVICE) == AP:
        nm('connection', 'down', 'id', AP)
        nm('device', 'set', DEVICE, 'autoconnect', 'yes')
        try:
            nm('device', 'wifi', 'list', 'ifname', DEVICE, '--rescan', 'yes')
        except (RuntimeError, subprocess.TimeoutExpired):
            # NetworkManager can still autoconnect after a failed explicit scan.
            print('ME193: Wi-Fi rescan failed; allowing normal autoconnect.', flush=True)


def join(ssid, key):
    # Leave every working profile intact until association and DHCP succeed.
    name = 'ME193-client-' + secrets.token_hex(6)
    try:
        load(name, ssid=ssid, key=key)
        leave_hotspot()
        activate(name)
        nm('connection', 'modify', name, 'connection.autoconnect', 'yes',
           'connection.autoconnect-priority', '100')
    except (RuntimeError, subprocess.TimeoutExpired):
        try:
            nm('connection', 'delete', 'id', name)
        finally:
            activate(AP)


def connected():
    # NM_DEVICE_STATE_ACTIVATED is local. Never test global Internet connectivity.
    return nm('-g', 'GENERAL.STATE', 'device', 'show', DEVICE).split()[0] == '100'


def watch():
    load(AP, ap=True, **credentials())
    # NetworkManager scans and attempts its saved autoconnect profiles at boot.
    # Each service start gets a fresh grace period, including after AP use.
    offline = time.monotonic()
    next_retry = offline + HOTSPOT_RETRY
    while True:
        if REQUEST.exists():
            request = json.loads(REQUEST.read_text())
            REQUEST.unlink()
            time.sleep(3)  # Let the Deck receive the acknowledgement before switching.
            if request == {'retry': True}:
                leave_hotspot()
            else:
                join(**request)
            offline = time.monotonic()
            next_retry = offline + HOTSPOT_RETRY
        elif connected():
            offline = time.monotonic()
            if offline >= next_retry:
                if (nm('-g', 'GENERAL.CONNECTION', 'device', 'show', DEVICE) == AP
                        and hotspot_idle()):
                    # Single radio: AP must stop before scanning as a client.
                    print('ME193: idle hotspot; retrying saved Wi-Fi.', flush=True)
                    leave_hotspot()
                    offline = time.monotonic()
                next_retry = offline + HOTSPOT_RETRY
        elif time.monotonic() - offline >= GRACE:
            # Avoid interrupting a connection which just obtained a lease.
            if not connected():
                activate(AP)
                print('ME193: no saved Wi-Fi connection; fallback hotspot active.', flush=True)
            offline = time.monotonic()
            next_retry = offline + HOTSPOT_RETRY
        time.sleep(1)


def request():
    # sudo -S may consume the first line, depending on the Pi's sudo policy.
    data = json.loads(sys.stdin.read().splitlines()[-1])
    if data:
        if data != {'retry': True}:
            validate(**data)
        if data.get('ssid') == credentials()['ssid']:
            raise ValueError('Choose a router network, not the Pi hotspot.')
        if REQUEST.exists():
            raise ValueError('A network change is already pending.')
        write_private(REQUEST, json.dumps(data))
    return dict(**credentials(), hostname=socket.gethostname(), queued=bool(data))


if __name__ == '__main__':
    os.umask(0o077)
    if sys.argv[1:] == ['request']:
        try:
            print(json.dumps(request()))
        except ValueError as exc:
            print(json.dumps(dict(error=str(exc))))
    else:
        watch()

"""Update an already paired Raspberry Pi over verified SSH."""
import json
from pathlib import Path
import secrets
import shlex


def trust_direct_alias(client, state_dir, port):
    """Require the same pinned SSH key even though the Pi has changed IP."""
    from .pairing import load_pairing
    from .wifi import DIRECT_IP
    original = load_pairing(state_dir).get('host')
    if not original:
        return
    def address(host):
        return host if int(port) == 22 else f'[{host}]:{port}'
    keys = client.get_host_keys()
    if address(DIRECT_IP) not in keys:
        for kind, key in keys.get(address(original), {}).items():
            keys.add(address(DIRECT_IP), kind, key)


def update_pi(host, username, password, state_dir, ssh_port=22, progress=lambda text:None, *, wifi=None, imu_setup=False):
    try:import paramiko
    except ImportError:raise RuntimeError('Update the controller application to install SSH support.') from None
    host,username=str(host).strip(),str(username).strip()
    if not host or not username or not 1<=int(ssh_port)<=65535 or '\n' in password or '\r' in password:
        raise ValueError('Enter the Pi address, SSH username, password, and valid SSH port.')
    helper=Path(__file__).resolve().parents[2]/'scripts/update_pi_remote.py'
    payload=helper.read_bytes()
    client=paramiko.SSHClient();sftp=None;remote=None
    class PairFirst(paramiko.RejectPolicy):
        def missing_host_key(self,*args):
            raise RuntimeError('This Pi is not trusted yet. Use Pair over SSH first, then Update Pi.')
    try:
        client.load_system_host_keys()
        known=Path(state_dir)/'ssh_known_hosts'
        if known.exists():client.load_host_keys(str(known))
        if wifi is not None or imu_setup:
            from .wifi import DIRECT_IP
            if host == DIRECT_IP:
                trust_direct_alias(client, state_dir, ssh_port)
        client.set_missing_host_key_policy(PairFirst())
        progress('Connecting to the Pi over SSH...')
        client.connect(hostname=host,port=int(ssh_port),username=username,password=password,
            allow_agent=False,look_for_keys=False,timeout=10,auth_timeout=10,banner_timeout=10)
        if wifi is not None:
            command = 'sudo -S -p "" /usr/bin/python3 -I /usr/local/lib/me193-wifi.py request'
            stdin, stdout, _ = client.exec_command(command, timeout=15)
            stdin.write(password + '\n' + json.dumps(wifi) + '\n')
            stdin.flush()
            stdin.channel.shutdown_write()
            line = stdout.readline(4096)
            if not line or stdout.channel.recv_exit_status():
                raise RuntimeError('Check sudo access and run Update Pi to install Wi-Fi support.')
            result = json.loads(line)
            if 'error' in result:
                raise RuntimeError(result['error'])
            return result
        sftp=client.open_sftp();sftp.get_channel().settimeout(20)
        remote=sftp.normalize('.')+'/.me193-update-'+secrets.token_hex(12)+'.py'
        with sftp.open(remote,'wx') as stream:stream.write(payload)
        sftp.chmod(remote,0o600)
        stdin,stdout,stderr=client.exec_command('python3 '+shlex.quote(remote),timeout=650)
        stdin.write(json.dumps({'password':password,'imu_setup':imu_setup})+'\n');stdin.flush();stdin.channel.shutdown_write()
        result=None
        for _ in range(100):
            line=stdout.readline(8193)
            if not line:break
            if len(line)>8192:raise RuntimeError('The Pi returned an invalid update response.')
            message=json.loads(line)
            if 'progress' in message:progress(str(message['progress']))
            if 'error' in message:raise RuntimeError(str(message['error']))
            if 'result' in message:result=message['result']
        if stdout.channel.recv_exit_status()!=0 or not isinstance(result,dict) or result.get('updated') is not True:
            raise RuntimeError('Pi update did not finish. Reconnect and retry; the robot service may be stopped.')
        if imu_setup:
            if result.get('imu_setup') is not True:
                raise RuntimeError('The Pi did not confirm IMU setup.')
            return {'host':host,'updated':True,'imu_setup':True}
        return {'host':host,'updated':True}
    except paramiko.BadHostKeyException:
        raise RuntimeError('The Pi SSH identity changed. Verify its identity before updating.') from None
    except paramiko.AuthenticationException:
        raise RuntimeError('SSH login failed. Check the Pi username and password.') from None
    except RuntimeError:raise
    except Exception:
        if wifi is not None:
            raise RuntimeError('Wi-Fi request failed. Check the Pi address and SSH connection.') from None
        raise RuntimeError('Pi update connection failed. Check Wi-Fi and SSH; the robot service may be stopped if installation had begun.') from None
    finally:
        if sftp:
            if remote:
                try:sftp.remove(remote)
                except Exception:pass
            try:sftp.close()
            except Exception:pass
        try:client.close()
        except Exception:pass

"""SSH-delivered Pi updater. Reads its sudo password from stdin, never argv."""
import getpass
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

SERVICE = 'me193-robot.service'
ORIGINS = {'https://github.com/maevebaksa/ME193', 'https://github.com/maevebaksa/ME193.git',
           'git@github.com:maevebaksa/ME193.git', 'ssh://git@github.com/maevebaksa/ME193.git'}


def run(args, repo, phase, *, password=None, timeout=60, check=True):
    env=dict(os.environ,GIT_TERMINAL_PROMPT='0',PIP_NO_INPUT='1')
    try:
        result=subprocess.run([str(a) for a in args],cwd=repo,env=env,
            input=password+'\n' if password is not None else None,
            capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=timeout)
    except (OSError,subprocess.TimeoutExpired):
        raise RuntimeError(phase+' could not finish. Check the Pi and retry the update.') from None
    if check and result.returncode:
        raise RuntimeError(phase+' failed. Check the Pi connection, account permissions, and available disk space.')
    return result


def write_config(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        tmp.write(data)
    try:
        os.replace(tmp.name, path)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


def configure_imu(repo, sudo, progress):
    python = repo/'.venv/bin/python'
    path = repo/'configs/robot.local.json'
    if not path.is_file() or path.is_symlink() or not (repo/'me193/robot/imu.py').is_file():
        raise RuntimeError('Missing robot configuration or IMU support. Run Update Pi first.')
    progress('Checking the Pi IMU driver...')
    probe = [python,'-c','from me193.robot.imu import LinuxIMU; import fcntl, ctypes']
    result = run(probe,repo,'IMU driver check',check=False)
    if result.returncode:
        detail = (result.stderr or '').strip().splitlines()
        reason = detail[-1][:180] if detail else 'Driver unavailable'
        raise RuntimeError('Run Update Pi first, then retry IMU setup. '+reason)
    progress('Enabling I2C and configuring the inverted IMU...')
    sudo('raspi-config','nonint','do_i2c','0')
    if 'i2c' not in run(['id','-nG',getpass.getuser()],repo,'Checking I2C access').stdout.split():
        sudo('usermod','-aG','i2c',getpass.getuser())
    sudo('systemctl','stop',SERVICE)
    changed = False
    try:
        original = path.read_bytes()
        cfg = json.loads(original)
        if not isinstance(cfg,dict) or not cfg.get('joints'):
            raise RuntimeError('Invalid robot configuration. Calibration was left unchanged.')
        cfg.update(imu_axes=[1,-2,-3], imu_level=False, imu_strength='low')
        write_config(path, (json.dumps(cfg,indent=2)+'\n').encode())
        changed = True
        progress('Starting the Pi service. Keep the inverted robot level and still.')
        sudo('systemctl','start',SERVICE)
        for _ in range(30):
            if (run(['systemctl','is-active','--quiet',SERVICE],repo,'Service check',check=False).returncode==0
                    and run(['ss','-H','-lun','sport = :19300'],repo,'Robot listener').stdout.strip()):
                return {'updated':True,'imu_setup':True}
            time.sleep(.5)
        raise RuntimeError('IMU setup failed to start the robot listener. Restoring previous configuration.')
    except Exception:
        if changed:
            write_config(path,original)
        sudo('systemctl','restart',SERVICE)
        raise


def update(password, progress, home=None, *, imu_setup=False):
    home=Path(home or Path.home()).resolve();repo=home/'ME193'
    if not repo.is_dir() or not (repo/'.venv/bin/python').is_file():
        raise RuntimeError('The Pi installation was not found at ~/ME193. Use the account that installed it.')
    if repo.resolve().parent != home:
        raise RuntimeError('The Pi checkout resolves outside this account home.')
    def git(*args,**kw):return run(['git','-c','gc.auto=0','-c','maintenance.auto=false',*args],repo,'Git update',**kw)
    def sudo(*args):return run(['sudo','-S','-p','',*args],repo,'Service administration',password=password)
    progress('Checking Pi installation and saved calibration...')
    if Path(git('rev-parse','--show-toplevel').stdout.strip()).resolve()!=repo.resolve():
        raise RuntimeError('The Pi checkout is not the expected repository root.')
    if git('remote','get-url','origin').stdout.strip() not in ORIGINS:
        raise RuntimeError('The Pi checkout does not use the official ME193 repository.')
    if git('branch','--show-current').stdout.strip()!='main':
        raise RuntimeError('The Pi checkout is not on main. Its branch was left unchanged.')
    if git('status','--porcelain','--untracked-files=no').stdout.strip():
        raise RuntimeError('The Pi has edited application files. They were preserved; update stopped.')
    unit=run(['systemctl','cat',SERVICE],repo,'Checking robot service').stdout
    if '# Managed by ME193 scripts/install-pi.sh' not in unit:
        raise RuntimeError('The robot service is not managed by the ME193 installer.')
    working=run(['systemctl','show',SERVICE,'--property=WorkingDirectory','--value'],repo,'Checking robot service').stdout.strip()
    owner=run(['systemctl','show',SERVICE,'--property=User','--value'],repo,'Checking robot service').stdout.strip()
    if working!=str(repo) or owner!=getpass.getuser():
        raise RuntimeError('The robot service belongs to another account or checkout. Use its installer account.')
    if imu_setup:
        return configure_imu(repo,sudo,progress)
    progress('Downloading the latest Pi software...')
    git('fetch','origin','main',timeout=180)
    revision=git('rev-parse','refs/remotes/origin/main').stdout.strip()
    if git('merge-base','--is-ancestor','HEAD',revision,check=False).returncode:
        raise RuntimeError('The Pi history differs from GitHub. Local files were preserved.')
    sudo('-v')  # Authenticate before stopping a working service.
    stopped=False
    try:
        progress('Stopping the robot service...')
        sudo('systemctl','stop',SERVICE);stopped=True
        progress('Installing Pi application files...')
        git('merge','--ff-only',revision,timeout=120)
        progress('Updating Pi dependencies. This may take several minutes...')
        run([repo/'.venv/bin/python','-m','pip','install','-e',str(repo)+'[robot]'],repo,'Pi dependency installation',timeout=600)
        run([repo/'.venv/bin/python','-c','import me193.robot.runtime, serial, bleak, gpiozero, lgpio'],repo,'Pi dependency validation')
        progress('Applying the forward-120 profile while preserving calibration and old gaits...')
        fd,unit_path=tempfile.mkstemp(prefix='me193-updated-',suffix='.service')
        os.close(fd)
        try:
            run([repo/'.venv/bin/python','-m','scripts.configure_forward120','--repo',repo,
                 '--home',home,'--user',getpass.getuser(),'--unit-output',unit_path],repo,'Robot profile migration')
            target='/etc/systemd/system/'+SERVICE
            sudo('cp','-p',target,target+'.backup-'+str(time.time_ns()))
            sudo('install','-m','0644',unit_path,target)
            sudo('systemctl','daemon-reload')
        finally:
            Path(unit_path).unlink(missing_ok=True)
        progress('Restarting the robot service, disarmed...')
        sudo('systemctl','restart',SERVICE)
        for _ in range(30):
            active=run(['systemctl','is-active','--quiet',SERVICE],repo,'Checking service',check=False).returncode==0
            listening=run(['ss','-H','-lun','sport = :19300'],repo,'Checking robot UDP listener').stdout.strip()
            if active and listening:
                stopped=False
                progress('Installing Wi-Fi fallback...')
                run(['sudo','-S','-p','','bash',repo/'scripts/install-wifi.sh'],repo,
                    'Wi-Fi fallback installation',password=password,timeout=180)
                progress('Pi update complete. Robot service is active on UDP 19300.')
                return {'updated':True,'revision':revision}
            time.sleep(1)
        raise RuntimeError('Robot service did not become ready on UDP 19300. Check servo power and USB connection.')
    except Exception as exc:
        if stopped:
            try:sudo('systemctl','stop',SERVICE)
            except Exception:pass
            raise RuntimeError(str(exc)+' The robot service was left stopped; retry Update Pi after correcting the issue.') from None
        raise


def main():
    def emit(message):print(json.dumps(message),flush=True)
    try:
        request=json.loads(sys.stdin.readline(16384))
        password=request['password']
        if not isinstance(password,str) or '\n' in password or '\r' in password:
            raise ValueError('Invalid password input.')
        result=update(password,lambda text:emit({'progress':text}),imu_setup=request.get('imu_setup') is True)
        emit({'result':result});return 0
    except Exception as exc:
        emit({'error':str(exc) if isinstance(exc,RuntimeError) else 'Pi update request could not be processed.'});return 1


if __name__=='__main__':sys.exit(main())

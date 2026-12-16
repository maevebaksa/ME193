"""Native Qt transport adapter: direct UDP, ordered work, urgent stop lane."""
from __future__ import annotations
import json
from pathlib import Path
import queue
import threading
import time

from PySide6.QtCore import QObject, Signal, Slot
from .server import RobotClient
from me193.updates import check_release, download_gaits


class Backend(QObject):
    telemetry = Signal(dict)
    completed = Signal(str, object)
    failed = Signal(str, str)
    connected_changed = Signal(bool)
    update_progress = Signal(str)
    _delivery = Signal(str, object, str, int)

    def __init__(self, host='127.0.0.1', port=19300, token='', parent=None):
        super().__init__(parent)
        self.host, self.port, self.token = host, int(port), token
        self.client = RobotClient(host, port, token)
        self.connected = False
        self.demo_mode_handler = None
        self._lock = threading.RLock()
        self._pending = set()
        self._generation = 0
        self._closed = False
        self._updating = False
        self._queue = queue.Queue(maxsize=16)
        self._delivery.connect(self._deliver)
        self._worker = threading.Thread(target=self._run, daemon=True, name='ME193-UDP')
        self._worker.start()

    def _enqueue(self, kind, work, urgent=False):
        with self._lock:
            if self._closed or kind in self._pending:
                return False
            generation = self._generation
            self._pending.add(kind)
        item = (kind, work, generation)
        if urgent:
            threading.Thread(target=self._execute, args=(item,), daemon=True).start()
        else:
            try:
                self._queue.put_nowait(item)
            except queue.Full:
                with self._lock: self._pending.discard(kind)
                self.failed.emit(kind, 'Controller is busy; wait for the current command')
                return False
        return True

    def _run(self):
        while True:
            item = self._queue.get()
            if item is None: return
            self._execute(item)

    def _execute(self, item):
        kind, work, generation = item
        result, error = None, ''
        with self._lock:
            cancelled = self._closed or (kind not in ('ssh_pair','software_update','pi_update','wifi_pi') and generation != self._generation)
        if not cancelled:
            try: result = work()
            except Exception as exc: error = str(exc) or type(exc).__name__
        with self._lock: self._pending.discard(kind)
        if not cancelled and not self._closed:
            self._delivery.emit(kind, result, error, generation)

    @Slot(str, object, str, int)
    def _deliver(self, kind, result, error, generation):
        if self._closed or (kind not in ('ssh_pair','software_update','pi_update','wifi_pi') and generation != self._generation): return
        if kind in ('software_update','pi_update'): self._updating = False
        if error:
            if kind in ('connect', 'heartbeat'):
                self.connected = False
                self.connected_changed.emit(False)
            self.failed.emit(kind, error)
            return
        if kind in ('connect', 'demo_mode'):
            self.connected = True
            self.connected_changed.emit(True)
        if isinstance(result, dict) and isinstance(result.get('telemetry'), dict):
            self.telemetry.emit(result['telemetry'])
        self.completed.emit(kind, result)

    def connect_robot(self, host, port, token):
        if self._updating:
            self.failed.emit('connect', 'Wait for the application update to finish'); return False
        if not isinstance(host, str) or not host.strip() or not 1 <= int(port) <= 65535:
            self.failed.emit('connect', 'Enter a valid robot address and UDP port')
            return False
        with self._lock:
            if 'connect' in self._pending: return False
            self._generation += 1
            previous = self.client
        self.connected = False
        self.connected_changed.emit(False)
        def connect():
            if previous.last_reply:
                previous.command('disarm')
            candidate = RobotClient(host.strip(), int(port), str(token))
            response = candidate.command('status')
            with self._lock:
                if self.client is not previous: return {}
                self.client = candidate
                self.host, self.port, self.token = host.strip(), int(port), str(token)
            return response
        return self._enqueue('connect', connect)

    def command(self, kind, payload=None):
        if self._updating and kind not in ('estop','disarm'):
            return False
        if not isinstance(kind, str) or not isinstance(payload if payload is not None else {}, dict):
            self.failed.emit(str(kind), 'Invalid command')
            return False
        try: payload = json.loads(json.dumps(payload or {}, allow_nan=False))
        except (ValueError, TypeError) as exc:
            self.failed.emit(kind, str(exc)); return False
        neutral = kind == 'manual' and all(payload.get(axis, 0) == 0 for axis in ('forward','turn','arm_x','arm_y'))
        urgent = kind in ('estop', 'disarm', 'servo_calibration_release') or neutral
        queue_kind = 'stop_motion' if neutral else kind
        if not self.connected and not urgent:
            self.failed.emit(kind, 'Connect to the robot first'); return False
        with self._lock:
            if queue_kind in self._pending: return False
            if urgent: self._generation += 1
            client = self.client
        return self._enqueue(queue_kind, lambda: client.command(kind, payload), urgent=urgent)

    def download_gaits(self, repo, gait_dir, model_id):
        if self._updating: return False
        def download():
            release = check_release(repo)
            paths = download_gaits(repo, Path(gait_dir), model_id)
            return {'tag':release['tag'], 'files':[str(p) for p in paths]}
        return self._enqueue('updates', download, urgent=True)

    def pair_ssh(self, host, username, password, state_dir, ssh_port=22, trusted_fingerprint=None):
        if self._updating: return False
        from .pairing import fetch_token
        return self._enqueue('ssh_pair', lambda: fetch_token(
            host, username, password, state_dir, ssh_port, trusted_fingerprint), urgent=True)

    def update_software(self):
        from .app_update import update_application
        with self._lock:
            if self._updating or self._closed: return False
            if self._pending.intersection({'ssh_pair','updates','connect','demo_mode'}):
                self.failed.emit('software_update','Wait for the current connection or download to finish'); return False
            self._updating = True
            self._generation += 1
            client = self.client
            must_disarm = self.connected or bool(client.last_reply)
        self.connected = False
        self.connected_changed.emit(False)
        def update():
            if must_disarm:
                self.update_progress.emit('Disarming robot before updating...')
                client.command('disarm')
            return update_application(Path(__file__).resolve().parents[2], self.update_progress.emit)
        queued = self._enqueue('software_update',update)
        if not queued:self._updating = False
        return queued

    def wifi_pi(self, host, username, password, state_dir, ssh_port, request):
        from .pi_update import update_pi
        if self._updating:
            return False
        def configure():
            if request and self.connected:
                self.client.command('disarm')
            return update_pi(host, username, password, state_dir, ssh_port, wifi=request)
        return self._enqueue('wifi_pi', configure, urgent=True)

    def network_changed(self):
        # The previous address is no longer reachable on this interface.
        with self._lock:
            self._generation += 1
            self.connected = False
            self.client = RobotClient(self.host, self.port, self.token)
        self.connected_changed.emit(False)

    def update_pi(self, host, username, password, state_dir, ssh_port=22, *, imu_setup=False):
        from .pi_update import update_pi
        with self._lock:
            if self._updating or self._closed: return False
            if self._pending.intersection({'ssh_pair','updates','connect','demo_mode'}):
                self.failed.emit('pi_update','Wait for the current operation to finish');return False
            self._updating=True;self._generation+=1
            client=self.client
            must_disarm=self.connected or bool(client.last_reply)
        self.connected=False;self.connected_changed.emit(False)
        def update():
            if must_disarm:client.command('disarm')
            options = {'imu_setup':True} if imu_setup else {}
            return update_pi(host,username,password,state_dir,ssh_port,self.update_progress.emit,**options)
        queued=self._enqueue('pi_update',update)
        if not queued:self._updating=False
        return queued

    def switch_demo_mode(self, setup):
        if self._updating: return False
        if self.demo_mode_handler is None:
            self.failed.emit('demo_mode', 'Mode switching is available only for the local simulator')
            return False
        with self._lock:
            if 'demo_mode' in self._pending: return False
            self._generation += 1
        self.connected = False
        self.connected_changed.emit(False)
        def switch():
            self.client.command('disarm')
            self.demo_mode_handler(bool(setup))
            self.client = RobotClient(self.host, self.port, self.token)
            for attempt in range(8):
                try: return self.client.command('status')
                except OSError:
                    if attempt == 7: raise
                    time.sleep(.15)
        return self._enqueue('demo_mode', switch)

    def shutdown(self):
        with self._lock:
            if self._closed: return
            self._closed = True
            self._generation += 1
            client = self.client
        def stop():
            try: client.command('disarm')
            except (OSError, ValueError): pass
        stopping = threading.Thread(target=stop, daemon=True)
        stopping.start()
        stopping.join(.65)
        try: self._queue.put_nowait(None)
        except queue.Full: pass

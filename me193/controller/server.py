"""Dependency-free localhost UI; robot transport uses acknowledged UDP JSON."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import socket
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


def _neutral_stop(kind, payload):
    return kind == 'manual' and all((payload or {}).get(axis, 0) == 0
                                    for axis in ('forward', 'turn', 'arm_x', 'arm_y'))


class RobotClient:
    def __init__(self, host="127.0.0.1", port=19300, token="", timeout=.18, retries=2):
        self.host, self.port, self.token = host, int(port), token
        self.timeout, self.retries = timeout, retries
        self.sequence = time.time_ns() // 1000
        self.lock = threading.Lock()
        self.wire_lock = threading.Lock()
        self.telemetry = {}
        self.last_reply = 0.
        self.last_reply_sequence = -1

    def command(self, kind, payload=None):
        if not isinstance(kind, str) or not kind:
            raise ValueError("Command type must be a nonempty string")
        if payload is not None and not isinstance(payload, dict):
            raise ValueError("Command payload must be an object")
        # A slow setup scan or lost normal request must not delay a stop packet.
        # Its later sequence safely makes a subsequently retried older command stale.
        try:
            if kind in ("estop", "disarm", "servo_calibration_release") or _neutral_stop(kind, payload):
                return self._command(kind, payload)
            with self.wire_lock:
                return self._command(kind, payload)
        except ConnectionRefusedError:
            raise ConnectionError(
                f'Robot UDP connection refused at {self.host}:{self.port}. '
                'SSH and token retrieval can still work while the robot service is stopped. '
                'Check me193-robot.service on the Pi and use UDP port 19300 (not SSH port 22).'
            ) from None

    def _command(self, kind, payload=None):
        # Packet loss repeats an identical envelope in _exchange. A stale
        # rejection is different: only these commands may get a fresh ID.
        for attempt in range(2):
            with self.lock:
                self.sequence += 1
                envelope = dict(version=1, id=uuid.uuid4().hex, seq=self.sequence,
                                type=kind, payload=payload or {}, token=self.token)
                address = (self.host, self.port)
            reply = self._exchange(address, envelope)
            if reply.get("ok"):
                break
            error = reply.get("error", "Robot rejected command")
            last = reply.get("last_seq")
            if error != "Stale sequence" or type(last) is not int or last < envelope['seq']:
                raise ValueError(error)
            with self.lock:
                # An urgent stop may already have advanced the counter.
                self.sequence = max(self.sequence, last)
            if kind not in ("status", "heartbeat", "disarm", "estop") and not _neutral_stop(kind, payload):
                raise ValueError("Sequence synchronized. Command not repeated. Check robot state before retrying.")
            if attempt:
                raise ValueError("Stale sequence after resync. Check for another active controller.")
        with self.lock:
            if envelope['seq'] >= self.last_reply_sequence:
                self.telemetry = reply.get("telemetry", self.telemetry)
                self.last_reply_sequence = envelope['seq']
            else:
                # A delayed heartbeat ACK cannot overwrite a newer stop state.
                reply['telemetry'] = self.telemetry
            self.last_reply = time.monotonic()
        return reply

    def _exchange(self, address, envelope):
        kind = envelope["type"]
        packet = json.dumps(envelope, allow_nan=False).encode()
        timeout = 30.0 if kind == "setup_scan" else 2.0 if kind.startswith('servo_calibration_') else 1.5 if kind.startswith("setup_") else self.timeout
        if len(packet) > 60000:
            raise ValueError("Command exceeds UDP payload limit")
        # A connected socket accepts replies only from the configured robot.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(address)
            for attempt in range(self.retries + 1):
                sock.send(packet)
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    sock.settimeout(max(.001, deadline - time.monotonic()))
                    try:
                        reply = json.loads(sock.recv(65535))
                    except socket.timeout:
                        break
                    except (ValueError, UnicodeError):
                        continue
                    if not isinstance(reply, dict) or reply.get("id") != envelope["id"]:
                        continue
                    if reply.get("version") != 1:
                        raise ValueError("Robot protocol version mismatch")
                    return reply
        raise TimeoutError("Robot did not acknowledge. Check Wi-Fi, address, token, and robot service.")


class ControllerServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, client, config_path, gait_dir):
        super().__init__(address, Handler)
        self.client = client
        self.config_path, self.gait_dir = Path(config_path), Path(gait_dir)


class Handler(BaseHTTPRequestHandler):
    server: ControllerServer

    def log_message(self, *_args):
        pass

    def respond(self, data, status=200, content_type="application/json"):
        body = json.dumps(data, allow_nan=False).encode() if content_type == "application/json" else data
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            return self.respond(Path(__file__).with_name("index.html").read_bytes(), content_type="text/html; charset=utf-8")
        if self.path == "/api/config":
            config = json.loads(self.server.config_path.read_text()) if self.server.config_path.exists() else {"joints": {}}
            return self.respond({"host": self.server.client.host, "port": self.server.client.port,
                                 "joints": config.get("joints", {}), "model_id": config.get("model_id", "unknown")})
        if self.path == "/api/gaits":
            from me193.shared import validate_gait
            gaits = []
            for file in self.server.gait_dir.glob("*.json"):
                try:
                    gaits.append(validate_gait(json.loads(file.read_text())))
                except (ValueError, KeyError, TypeError):
                    continue
            return self.respond(gaits)
        self.respond({"error": "Not found"}, 404)

    def reject_post(self, message):
        # Closing with unread POST bytes can reset the connection on Windows,
        # discarding the 403 response. Drain only a bounded, declared body;
        # never parse rejected input or wait indefinitely for a hostile sender.
        previous_timeout = self.connection.gettimeout()
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if 0 < size <= 100000 and not self.headers.get("Transfer-Encoding"):
                deadline = time.monotonic() + 1.0
                while size and time.monotonic() < deadline:
                    self.connection.settimeout(max(.001, deadline - time.monotonic()))
                    chunk = self.rfile.read1(min(size, 16384))
                    if not chunk:
                        break
                    size -= len(chunk)
        except (ValueError, OSError):
            pass
        finally:
            self.connection.settimeout(previous_timeout)
        self.close_connection = True
        return self.respond({"error": message}, 403)

    def do_POST(self):
        # Custom header blocks drive-by cross-origin forms; no CORS is enabled.
        if self.headers.get("X-ME193") != "1":
            return self.reject_post("Local controller header required")
        origin = self.headers.get("Origin")
        if origin and origin not in (f"http://127.0.0.1:{self.server.server_port}", f"http://localhost:{self.server.server_port}"):
            return self.reject_post("Foreign origin rejected")
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 100000:
                raise ValueError("Invalid request size")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError("Request body must be a JSON object")
            if self.path == "/api/connect":
                host = str(data["host"]).strip()
                port = int(data.get("port", 19300))
                if not host or not 1 <= port <= 65535:
                    raise ValueError("Enter a robot hostname and valid port")
                old = self.server.client
                if old.last_reply:
                    old.command("disarm")
                candidate = RobotClient(host, port, str(data.get("token", "")))
                result = candidate.command("status")
                self.server.client = candidate
                return self.respond(result)
            if self.path == "/api/command":
                return self.respond(self.server.client.command(data["type"], data.get("payload", {})))
            if self.path == "/api/updates":
                return self.respond(self.update_gaits(data))
            return self.respond({"error": "Not found"}, 404)
        except (ValueError, KeyError, TypeError, OSError, RuntimeError) as exc:
            self.respond({"error": str(exc)}, 400)

    def update_gaits(self, data):
        from me193.updates import check_release, download_gaits
        repository = data.get("repository", "maevebaksa/ME193")
        release = check_release(repository)
        config = json.loads(self.server.config_path.read_text())
        files = download_gaits(repository, self.server.gait_dir, config["model_id"])
        return {"ok": True, "result": {"release": release["tag"], "gaits": [p.name for p in files]}}


def main():
    parser = argparse.ArgumentParser(description="ME193 Steam Deck mission control")
    parser.add_argument("--robot", default="127.0.0.1")
    parser.add_argument("--robot-port", type=int, default=19300)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--config", default="configs/robot.json")
    parser.add_argument("--gaits", default="gaits")
    args = parser.parse_args()
    client = RobotClient(args.robot, args.robot_port, os.environ.get("ME193_TOKEN", ""))
    server = ControllerServer(("127.0.0.1", args.port), client, args.config, args.gaits)
    print(f"ME193 controller: http://127.0.0.1:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            server.client.command("disarm")
        except (OSError, ValueError):
            pass
        server.server_close()

"""Detect a direct Pi link without making network calls on the Qt thread."""
import re
import shutil
import sys

from PySide6.QtCore import QProcess, QProcessEnvironment, QTimer

DIRECT_IP = '10.42.0.1'


def active_hotspot(output):
    """Return None while disconnected, '' on ordinary Wi-Fi, or the Pi SSID."""
    for line in output.splitlines():
        line = line.lstrip()
        if line.startswith('ssid '):  # iw dev
            ssid = line[5:]
        elif line.startswith('*:'):  # nmcli fallback
            ssid = line[2:]
        else:
            continue
        if ssid:
            return ssid if re.fullmatch(r'ME193-[0-9a-f]{6}', ssid) else ''
    return None


class WifiMonitor:
    def __init__(self, owner):
        self.owner = owner
        self.iw = shutil.which("iw")
        self.process = QProcess(owner)
        env = QProcessEnvironment.systemEnvironment()
        env.insert('LC_ALL', 'C')
        self.process.setProcessEnvironment(env)
        self.process.finished.connect(self.finished)
        self.timer = QTimer(owner)
        self.timer.timeout.connect(self.poll)
        if sys.platform.startswith('linux'):
            self.timer.start(3000)
            self.poll()

    def poll(self):
        if self.process.state() != QProcess.NotRunning:
            return
        if self.iw:
            self.process.start(self.iw, ['dev'])
        else:
            # SteamOS images without iw can use NetworkManager without a scan.
            self.process.start('nmcli', ['-w', '2', '-t', '-f', 'IN-USE,SSID',
                                         'device', 'wifi', 'list', '--rescan', 'no'])

    def finished(self, code, status):
        output = bytes(self.process.readAllStandardOutput()).decode(errors='replace')
        self.process.readAllStandardError()
        if code == 0 and status == QProcess.NormalExit:
            ssid = active_hotspot(output)
            if ssid is not None:
                self.owner.wifi_changed(ssid)

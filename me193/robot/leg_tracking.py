"""Sliced LX-16A position monitoring on the Pi's existing serial owner."""
from collections import deque
import math
import os


class LegTracking:
    # Four front joints twice per sweep, all four rear joints once.
    order = ('fr_knee','fl_knee','rr_knee','fr_hip','fl_hip','rl_knee',
             'fr_knee','fl_knee','rr_hip','fr_hip','fl_hip','rl_hip')

    def __init__(self, port, joints):
        self.port = port
        self.joints = joints
        self.index = 0
        self.pending = None
        self.history = deque(maxlen=3)
        self.samples = {}
        self.strikes = {}
        self.misses = {}
        self.fault = None
        self.skipped = 0
        self.consecutive_skips = 0
        self.last_attempt = None

    def reset(self):
        self.pending = None
        self.history.clear()
        self.strikes.clear()
        self.samples.clear()
        self.misses.clear()
        self.consecutive_skips = 0
        self.fault = None
        self.last_attempt = None

    def skip(self):
        self.skipped += 1
        self.consecutive_skips += 1

    def request(self, targets, now):
        """Called only after all motion packets, with no outstanding query."""
        if self.last_attempt is None or now-self.last_attempt > .08:
            self.history.clear()
            self.strikes.clear()
        self.last_attempt = now
        self.history.append(dict(targets))
        name = self.order[self.index]
        self.index = (self.index + 1) % len(self.order)
        joint = self.joints[name]
        address = joint['id']
        packet = bytes((85,85,address,3,28,(~(address+31)) & 255))
        try:
            # pyserial opens the Linux tty O_NONBLOCK. Never wait for a reply,
            # flush the transmitter or change the driver's ordinary timeouts.
            if self.port.out_waiting > 105:
                self.skip()
                return
            if os.write(self.port.fileno(), packet) != len(packet):
                self.skip()
                return
        except OSError:
            self.skip()
            return
        self.consecutive_skips = 0
        refs = [math.degrees(p[name]) for p in self.history]
        self.pending = name, now, refs

    def collect(self, now):
        if self.pending is None:
            return
        name, sent, refs = self.pending
        self.pending = None
        joint = self.joints[name]
        try:
            count = min(128, self.port.in_waiting)
            data = os.read(self.port.fileno(), count) if count else b''
        except OSError:
            data = b''
        header = bytes((85,85,joint['id'],5,28))
        start = data.rfind(header)
        packet = data[start:start+8] if start >= 0 else b''
        if (len(packet)!=8 or sum(packet[2:]) % 256 != 255 or now-sent > .06
                or int.from_bytes(packet[5:7],'little') > 1000):
            self.misses[name] = self.misses.get(name,0)+1
            self.strikes[name] = 0
            return
        self.misses[name] = 0
        raw = int.from_bytes(packet[5:7],'little') * .24
        actual = (raw-joint['zero_deg'])/joint['direction']
        # The request follows the command on the wire, before its timed
        # interpolation completes. Discount the last two ticks of travel.
        error = actual - min(max(actual,min(refs)),max(refs))
        old = self.samples.get(name)
        if old is None or sent-old['time'] > .4:
            self.strikes[name] = 0
        self.strikes[name] = self.strikes.get(name,0)+1 if abs(error)>15 else 0
        peak = max(abs(error), old['peak_excess_deg'] if old else 0.)
        self.samples[name] = dict(time=sent, target_deg=round(refs[-1],2),
            peak_excess_deg=round(peak,2),
            actual_deg=round(actual,2), error_deg=round(actual-refs[-1],2),
            excess_deg=round(error,2))
        if self.strikes[name]>=3:
            self.fault = name

    def status(self, now):
        missing = [n for n,v in self.misses.items() if v>=3]
        if self.last_attempt is not None and now-self.last_attempt < .1:
            missing.extend(n for n,v in self.samples.items() if now-v['time']>.8 and n not in missing)
        return dict(fault=self.fault, missing=missing, skipped=self.skipped, degraded=self.consecutive_skips>=10,
                    samples={k:dict(v,age_ms=round(1000*(now-v['time']))) for k,v in self.samples.items()})

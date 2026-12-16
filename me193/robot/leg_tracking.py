"""Sliced LX-16A position monitoring on the Pi's existing serial owner."""
from collections import deque
import math
import os


class LegTracking:
    MODES = ('warning', 'stop', 'adaptive', 'strict')

    # Four front joints twice per sweep, all four rear joints once.
    default_order = ('fr_knee','fl_knee','rr_knee','fr_hip','fl_hip','rl_knee',
             'fr_knee','fl_knee','rr_hip','fr_hip','fl_hip','rl_hip')

    # Same bus budget. In Strict mode poll the labeled FR knee every
    # third tick and retain all eight joints in the twelve-tick sweep.
    strict_order = ('fr_knee','fl_knee','rr_knee','fr_knee','fl_hip','rl_knee',
                    'fr_knee','fl_knee','rr_hip','fr_knee','fr_hip','rl_hip')

    @property
    def order(self):
        return self.strict_order if self.mode == 'strict' else self.default_order

    def __init__(self, port, joints):
        self.port = port
        self.joints = joints
        self.index = 0
        self.mode = 'stop'
        self.alert_count = 0
        self.history = deque(maxlen=3)
        self.skipped = 0
        self.reset()

    def reset(self):
        self.index = 0
        self.pending = None
        self.history.clear()
        self.strikes = {}
        self.suspected_stalls = set()
        self.last_alert = None
        self.samples = {}
        self.misses = {}
        self.consecutive_skips = 0
        self.fault = None
        self.last_attempt = None
        self.warning = None
        self.warning_until = 0.
        self.lag_count = {}
        self.good_count = {}
        self.limits = {}
        self.severe_since = {}
        self.unconfirmed = {}
        self.factor = 1.

    def observe(self, name, error, now):
        # Each joint must qualify independently. Other joints cannot clear it.
        # Preserve short events across UDP replies without changing control.
        was_stalled = bool(self.suspected_stalls)
        self._observe(name,error,now)
        if self.suspected_stalls and not was_stalled and self.factor >= 1.:
            self.alert_count += 1
            self.last_alert = now,name

    def _observe(self, name, error, now):
        self.unconfirmed[name] = 0.
        error = abs(error)
        self.strikes[name] = self.strikes.get(name,0)+1 if error>15 else 0
        # The alert is observational only. Missing replies do not count as
        # position errors or recovery. One fresh in-tolerance sample clears it.
        if self.strikes[name] >= 3:
            self.suspected_stalls.add(name)
        elif error <= 6:
            self.suspected_stalls.discard(name)
        if self.mode not in ('adaptive','strict'):
            if self.strikes[name]>=3:
                if self.mode=='stop':
                    self.fault = name
                else:
                    self.warning, self.warning_until = name, now+1.5
            return
        strict = self.mode == 'strict' and name == 'fr_knee'
        if strict and error > 8:
            cap = .25 if error > 15 else .5 if error > 12 else .75
            self.limits[name] = min(cap,self.limits.get(name,1.))
        self.lag_count[name] = self.lag_count.get(name,0)+1 if error>10 else 0
        self.good_count[name] = self.good_count.get(name,0)+1 if error<=6 else 0
        if error>15:
            since = self.severe_since.setdefault(name,now)
            if now-since>=(.5 if strict else 1.5) and self.strikes[name]>=3:
                self.fault = name
        else:
            self.severe_since.pop(name,None)
        if self.strikes[name]>=3:
            self.limits[name] = .25
        elif self.lag_count[name]>=2:
            self.limits[name] = min(.5,self.limits.get(name,1.))
        elif self.good_count[name]>=2:
            self.limits.pop(name,None)

    def advance(self, dt, walking=True):
        if self.mode not in ('adaptive','strict'):
            return
        for name in self.limits:
            # Intentional pauses do not produce position requests.
            if walking:
                self.unconfirmed[name] += dt
            if self.unconfirmed[name]>.9:
                self.fault = name
                return
        # Reduce immediately, recover gradually. Never alter the user's speed.
        if self.factor >= 1. and self.limits and not self.suspected_stalls:
            name = min(self.limits,key=self.limits.get)
            sample = self.samples.get(name)
            if sample:
                self.alert_count += 1
                self.last_alert = sample['time'],name
        self.factor = min(min(self.limits.values(),default=1.), self.factor+dt*.8)

    def break_streak(self,name):
        self.strikes[name] = self.good_count[name] = self.lag_count[name] = 0
        self.severe_since.pop(name,None)

    def skip(self):
        self.skipped += 1
        self.consecutive_skips += 1

    def request(self, targets, now):
        """Called only after all motion packets, with no outstanding query."""
        if self.last_attempt is None or now-self.last_attempt > .08:
            self.history.clear()
            self.strikes.clear()
            self.lag_count.clear()
            self.good_count.clear()
            self.severe_since.clear()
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
            self.break_streak(name)
            return
        self.misses[name] = 0
        raw = int.from_bytes(packet[5:7],'little') * .24
        actual = (raw-joint['zero_deg'])/joint['direction']
        # The request follows the command on the wire, before its timed
        # interpolation completes. Discount the last two ticks of travel.
        error = actual - min(max(actual,min(refs)),max(refs))
        old = self.samples.get(name)
        if old is None or sent-old['time'] > .4:
            self.break_streak(name)
        peak = max(abs(error), old['peak_excess_deg'] if old else 0.)
        self.samples[name] = dict(time=sent, target_deg=round(refs[-1],2),
            peak_excess_deg=round(peak,2),
            actual_deg=round(actual,2), error_deg=round(actual-refs[-1],2),
            excess_deg=round(error,2))
        self.observe(name,error,sent)

    def status(self, now):
        missing = [n for n,v in self.misses.items() if v>=3]
        if self.last_attempt is not None and now-self.last_attempt < .1:
            missing.extend(n for n,v in self.samples.items() if now-v['time']>.8 and n not in missing)
        return dict(mode=self.mode, factor=round(self.factor,3),
                    suspected_stalls=sorted(self.suspected_stalls),
                    alert_count=self.alert_count,
                    recent_alert=self.last_alert[1] if self.last_alert and 0 <= now-self.last_alert[0] <= 1. else None,
                    warning=self.warning if now<self.warning_until else None,
                    limiting_joint=min(self.limits,key=self.limits.get,default=None),
                    fault=self.fault, missing=missing, skipped=self.skipped, degraded=self.consecutive_skips>=10,
                    samples={k:dict(v,age_ms=round(1000*(now-v['time']))) for k,v in self.samples.items()})

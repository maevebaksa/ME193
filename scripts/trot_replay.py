"""Replay 50 Hz walking with the Pi watchdog and simulated position samples."""
import json
import math
from pathlib import Path

from me193.robot.hardware import DryRunHardware
from me193.robot.leg_tracking import LegTracking
from me193.robot.runtime import RobotRuntime
from me193.robot.standing import trot_stance


class SimTracking(LegTracking):
    # Use the Pi polling order and three-target history, with ideal transport.
    def request(self, targets, now):
        self.history.append(dict(targets))
        name = self.order[self.index]
        self.index = (self.index+1) % len(self.order)
        refs = [math.degrees(p[name]) for p in self.history]
        joint = self.joints[name]
        raw = joint['zero_deg'] + joint['direction']*math.degrees(self.actual[name])
        angle = (round(raw/.24)*.24-joint['zero_deg'])/joint['direction']
        self.pending = name, angle-min(max(angle,min(refs)),max(refs)), now

    def collect(self, now):
        if self.pending:
            self.observe(*self.pending)
            self.pending = None


class Replay:
    def __init__(self, gait, scale):
        self.now = 0.
        cfg = json.loads((Path(__file__).resolve().parents[1]/'configs/robot-forward120.json').read_text())
        cfg.update(gait_speed_scale=scale,tracking_mode='adaptive')
        hw = DryRunHardware(cfg)
        hw.tracking = SimTracking(None, cfg['joints'])
        self.runtime = RobotRuntime(cfg,[gait],hardware=hw,clock=lambda:self.now)
        self.runtime.dispatch('arm',{})
        if gait.get('metadata',{}).get('inverted'):
            self.runtime.dispatch('trot_stand',{})
            for tick in range(252):
                self.now = (tick-251)*.02
                self.runtime.last_seen = self.now
                self.runtime.tick()
        else:
            hw.move(trot_stance(cfg,gait))
        self.runtime.dispatch('manual',{'forward':1})
        self.low = 1.

    def __call__(self, elapsed, actual):
        self.now = elapsed
        r = self.runtime
        r.last_seen = elapsed
        r.tracking.actual = actual
        r.tick()
        self.low = min(self.low, r.tracking.factor)
        return dict(r.hardware.positions)

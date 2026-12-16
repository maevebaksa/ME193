"""LSM6DSOX tilt in the inverted walking frame (+X forward, +Y left, +Z up)."""
import math
import threading
import time

from me193.leg_coordinates import planar_fk, planar_ik
from .trajectory_transition import _check_joint


class Complementary:
    def __init__(self):
        self.last = None
        self.roll = self.pitch = 0.

    def update(self, now, accel, gyro):
        if not all(map(math.isfinite, (now, *accel, *gyro))):
            raise ValueError("Invalid IMU sample")
        ax, ay, az = accel
        gx, gy, _ = map(float, gyro)
        dt = now-self.last if self.last is not None else 1.
        trusted = abs(math.hypot(*accel)-9.807) < 1.3 and az > 7.
        ra = math.atan2(ay, az)
        pa = math.atan2(-ax, math.hypot(ay, az))
        if not 0 < dt <= .1:
            if not trusted:
                self.last = None
                return None
            self.roll, self.pitch = ra, pa
        else:
            # Small-angle gyro integration with a 0.5 s gravity reference.
            blend = -math.expm1(-dt/.5) if trusted else 0.
            self.roll += gx*dt
            self.pitch += gy*dt
            self.roll += blend*(ra-self.roll)
            self.pitch += blend*(pa-self.pitch)
        self.last = now
        if az < 0 or max(abs(self.roll), abs(self.pitch)) > .35:
            self.last = None
            return None
        return now, self.roll, self.pitch


STRENGTHS = {'low': .5, 'normal': 1., 'strong': 1.5}


def level(config, targets, sample, now):
    """Apply at most 1, 2 or 3 mm, preserving horizontal position and the knee branch."""
    if sample is None or not 0 <= now-sample[0] <= .08:
        return targets
    _, roll, pitch = sample
    strength = STRENGTHS.get(config.get('imu_strength','normal'),1.)
    adjusted = targets.copy()
    for leg in ('fl','fr','rl','rr'):
        hip, knee = leg+'_hip', leg+'_knee'
        x, depth = planar_fk(-targets[hip], -targets[knee])
        # Original left legs are on the right after a half roll.
        side = -1 if leg[1]=='l' else 1
        front = 1 if leg[0]=='f' else -1
        delta = .20*(front*(.085+x)*pitch - side*.09*roll)
        try:
            h,k = planar_ik(x, depth+strength*max(-.002,min(.002,delta)))
            adjusted[hip] = _check_joint(config,hip,-h)
            adjusted[knee] = _check_joint(config,knee,-k)
        except ValueError:
            return targets
    return adjusted


class Reader:
    """Only this background thread accesses I2C. Publish immutable snapshots."""
    def __init__(self, axes):
        if sorted(map(abs,axes)) != [1,2,3] or any(type(i)!=int for i in axes):
            raise ValueError("imu_axes must be a signed permutation of [1,2,3]")
        a,b,c = axes
        if (abs(a)-abs(b))*(abs(b)-abs(c))*(abs(c)-abs(a))*a*b*c < 0:
            raise ValueError("imu_axes must be right handed")
        self.axes = axes
        self.sample = None
        self.state = 'starting'
        self.done = threading.Event()

    def transform(self, values):
        return tuple(values[abs(i)-1]*(1 if i>0 else -1) for i in self.axes)

    def start(self):
        threading.Thread(target=self.run,daemon=True,name='imu').start()

    def run(self):
        try:
            import board
            from adafruit_lsm6ds.lsm6dsox import LSM6DSOX
            bus = board.I2C()
            try:
                device = LSM6DSOX(bus,address=0x6a)
            except (ValueError, OSError, RuntimeError):
                device = LSM6DSOX(bus,address=0x6b)
            self.state = 'hold still and level'
            filt = Complementary()
            stationary = []
            while not self.done.wait(.01):
                t = time.monotonic()
                acc = self.transform(device.acceleration)
                gyro = self.transform(device.gyro)
                if len(stationary)<100:
                    if math.dist(acc,(0,0,9.807)) > .85 or math.hypot(*gyro) > .06:
                        stationary.clear()
                        continue
                    stationary.append(gyro)
                    if len(stationary)==100:
                        bias = tuple(sum(v)/100 for v in zip(*stationary))
                    continue
                self.sample = filt.update(t,acc,tuple(g-b for g,b in zip(gyro,bias)))
                self.state = 'ready' if self.sample else 'outside tilt range'
        except Exception as exc:
            self.sample = None
            self.state = 'IMU offline: '+str(exc)[:100]
            print(self.state,flush=True)

    def status(self, now):
        s = self.sample
        if s is None:
            return dict(state=self.state)
        if now-s[0] > .08:
            return dict(state='stale')
        return dict(state='ready',roll_deg=math.degrees(s[1]),pitch_deg=math.degrees(s[2]))


if __name__ == '__main__':
    import sys
    reader = Reader([int(i) for i in sys.argv[1:]] or [1,-2,-3])
    reader.start()
    try:
        while True:
            time.sleep(.25)
            print(reader.status(time.monotonic()),flush=True)
            if reader.state.startswith('IMU offline'):
                raise SystemExit(1)
    finally:
        reader.done.set()

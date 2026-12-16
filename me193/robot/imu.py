"""LSM6DSOX tilt in the inverted walking frame (+X forward, +Y left, +Z up)."""
import math
import ctypes as c
from collections import deque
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


class Message(c.Structure):
    _fields_ = [('addr',c.c_uint16),('flags',c.c_uint16),
                ('length',c.c_uint16),('buf',c.c_void_p)]
class Transfer(c.Structure):
    _fields_ = [('messages',c.POINTER(Message)),('count',c.c_uint32)]


class I2CDevice:
    def read(self, register, count):
        import fcntl
        pointer = c.c_uint8(register)
        data = (c.c_uint8 * count)()
        messages = (Message*2)(Message(self.address,0,1,c.addressof(pointer)),
                               Message(self.address,1,count,c.addressof(data)))
        if fcntl.ioctl(self.bus,0x0707,Transfer(messages,2)) != 2:  # I2C_RDWR
            raise OSError('Incomplete IMU read')
        return bytes(data)

class LinuxMagnetometer(I2CDevice):
    """Optional LIS3MDL on the Adafruit 4517. Use a separate bus handle."""
    def __init__(self, bus):
        import fcntl
        self.bus = bus
        for address in (0x1c,0x1e):
            try:
                fcntl.ioctl(bus,0x0703,address)
                self.address = address
                if self.read(0x0f,1)[0] == 0x3d:
                    break
            except OSError:
                continue
        else:
            raise OSError('LIS3MDL unavailable')
        # LIS3MDL datasheet sections 7.2-7.6. 20 Hz, �4 gauss, high
        # resolution, block data update, then continuous conversion.
        for reg,value in ((0x20,0x74),(0x21,0),(0x23,0x0c),(0x24,0x40),(0x22,0)):
            if bus.write(bytes((reg,value))) != 2:
                raise OSError('Incomplete magnetometer configuration')

    def sample(self):
        import struct
        if not self.read(0x27,1)[0] & 8:
            return None
        # Set the auto-increment bit for the six output registers.
        return tuple(v*100/6842 for v in struct.unpack('<3h',self.read(0xa8,6)))


def magnetic_heading(acc, field):
    """Clockwise degrees from magnetic north in the +X forward, +Y left frame."""
    gravity = math.hypot(*acc)
    if not 7.8 <= gravity <= 11.8 or not 10 <= math.hypot(*field) <= 100:
        return None
    x,y,z = (v/gravity for v in acc)
    mx,my,mz = field
    # Project forward onto the horizontal plane. Left is up cross forward.
    span = math.hypot(y,z)
    if span < .2:
        return None
    forward = (mx-x*(mx*x+my*y+mz*z))/span
    left = (my*z-mz*y)/span
    if math.hypot(forward,left) < 3:
        return None
    return round(math.degrees(math.atan2(left,forward))) % 360


class LinuxIMU(I2CDevice):
    """LSM6DSOX on the Pi header bus. No GPIO or board detection imports."""
    def __init__(self, bus):
        import fcntl
        self.bus = bus
        errors = []
        for address in (0x6a, 0x6b):
            try:
                fcntl.ioctl(bus, 0x0703, address)  # I2C_SLAVE, never force a busy device
                self.address = address
                chip = self.read(0x0f, 1)[0]
            except OSError as exc:
                errors.append(f'{address:#x} errno {exc.errno}')
                continue
            if chip == 0x6c:
                break
            errors.append(f'{address:#x} ID {chip:#x}')
        else:
            raise RuntimeError('Expected LSM6DSOX ID 0x6c. '+', '.join(errors))
        # ST LSM6DSOX datasheet, sections 9.15–9.17. Enable block update
        # and address increment, then 104 Hz, ±2 g and ±250 degrees/s.
        for reg,value in ((0x12,0x44),(0x10,0x40),(0x11,0x40)):
            if bus.write(bytes((reg,value))) != 2:
                raise OSError('Incomplete IMU configuration write')
        time.sleep(.1)

    def sample(self):
        import struct
        raw = struct.unpack('<6h',self.read(0x22,12))
        return (tuple(v*.000061*9.80665 for v in raw[3:]),
                tuple(math.radians(v*.00875) for v in raw[:3]))


class Reader:
    """Independent sensor workers publish immutable snapshots."""
    def __init__(self, axes):
        if sorted(map(abs,axes)) != [1,2,3] or any(type(i)!=int for i in axes):
            raise ValueError("imu_axes must be a signed permutation of [1,2,3]")
        a,b,c = axes
        if (abs(a)-abs(b))*(abs(b)-abs(c))*(abs(c)-abs(a))*a*b*c < 0:
            raise ValueError("imu_axes must be right handed")
        self.axes = axes
        self.magnetic_sample = None
        self.gravity_sample = None
        self.sample = None
        self.state = 'starting'
        self.done = threading.Event()
        self.reset_requested = threading.Event()

    def recalibrate(self):
        if self.state.startswith('IMU offline'):
            raise ValueError('Reconnect the IMU. The Pi retries every two seconds.')
        self.reset_requested.set()
        self.sample = None
        self.state = 'waiting for stationary samples'

    def transform(self, values):
        return tuple(values[abs(i)-1]*(1 if i>0 else -1) for i in self.axes)

    def start(self):
        threading.Thread(target=self.run,daemon=True,name='imu').start()
        threading.Thread(target=self.run_compass,daemon=True,name='compass').start()

    def run_compass(self):
        # A missing compass must never disable or delay the leveling worker.
        while not self.done.is_set():
            try:
                with open('/dev/i2c-1','r+b',buffering=0) as bus:
                    compass = LinuxMagnetometer(bus)
                    while not self.done.wait(.04):
                        field = compass.sample()
                        if field is not None:
                            self.magnetic_sample = time.monotonic(),self.transform(field)
            except OSError:
                self.magnetic_sample = None
                self.done.wait(2.)

    def run(self):
        while not self.done.is_set():
            try:
                with open('/dev/i2c-1','r+b',buffering=0) as bus:
                    self.collect(LinuxIMU(bus))
                return
            except Exception as exc:
                self.sample = self.gravity_sample = None
                reason = str(exc)[:100]
                if isinstance(exc, FileNotFoundError):
                    reason = 'No /dev/i2c-1. Enable I2C and reboot the Pi.'
                elif isinstance(exc, PermissionError):
                    reason = 'Pi service user needs access to /dev/i2c-1 (i2c group).'
                message = 'IMU offline: '+reason+' (retrying)'
                if self.state != message:
                    print(message,flush=True)
                self.state = message
                self.done.wait(2.)

    def collect(self, device):
        self.state = 'waiting for stationary samples'
        filt = Complementary()
        stationary = deque(maxlen=60)
        bias = None
        while not self.done.wait(.01):
            if self.reset_requested.is_set():
                self.reset_requested.clear()
                self.sample = None
                stationary.clear()
                bias = None
                filt = Complementary()
            t = time.monotonic()
            acceleration, angular_rate = device.sample()
            acc = self.transform(acceleration)
            self.track_gravity(t,acc)
            gyro = self.transform(angular_rate)
            if bias is None:
                # Calibrate only gyro bias. Gravity still defines absolute tilt.
                ax,ay,az = acc
                gravity = math.hypot(*acc)
                roll = math.atan2(ay,az)
                pitch = math.atan2(-ax,math.hypot(ay,az))
                angles = f'roll {math.degrees(roll):+.1f}, pitch {math.degrees(pitch):+.1f} deg'
                speed = math.hypot(*gyro)
                reason = None
                if abs(gravity-9.807) > .85:
                    reason = f'unsteady acceleration {gravity/9.807:.2f} g'
                elif az <= 0:
                    reason = f'check inverted mount and Z axis (Z {az/9.807:+.2f} g)'
                elif max(abs(roll),abs(pitch)) > .35:
                    reason = 'reduce tilt below 20 deg | '+angles
                elif speed > .06:
                    reason = f'hold still | gyro {math.degrees(speed):.1f} deg/s'
                if reason:
                    stationary.clear()
                    self.state = reason
                    continue
                stationary.append((acc,gyro))
                self.state = f'calibrating {len(stationary)}/{stationary.maxlen} | '+angles
                if len(stationary) < stationary.maxlen:
                    continue
                # Reject drift and vibration even when the mean looks steady.
                n = len(stationary)
                mean = tuple(sum(axis)/n for axis in zip(*(a for a,g in stationary)))
                offset = tuple(sum(axis)/n for axis in zip(*(g for a,g in stationary)))
                if (sum(math.dist(a,mean)**2 for a,g in stationary) > n*.12**2 or
                        sum(math.dist(g,offset)**2 for a,g in stationary) > n*.015**2):
                    self.state = 'vibration detected | rest on a steady surface'
                    continue
                bias = offset
            self.sample = filt.update(t,acc,tuple(g-b for g,b in zip(gyro,bias)))
            self.state = 'ready' if self.sample else 'outside tilt range'

    def track_gravity(self, now, acc):
        # Audio only. Smooth gravity independently of the leveling filter,
        # which deliberately rejects large tilt angles.
        if not 7.8 <= math.hypot(*acc) <= 11.8:
            return
        old = self.gravity_sample
        if old and 0 < now-old[0] <= .1:
            weight = -math.expm1(-(now-old[0])/.08)
            acc = tuple(a+weight*(b-a) for a,b in zip(old[1],acc))
        self.gravity_sample = now,acc

    def status(self, now):
        result = self.level_status(now)
        raw = self.gravity_sample
        if raw and 0 <= now-raw[0] <= .08 and 7.8 <= math.hypot(*raw[1]) <= 11.8:
            magnetic = self.magnetic_sample
            if magnetic and 0 <= now-magnetic[0] <= .2:
                heading = magnetic_heading(raw[1],magnetic[1])
                if heading is not None:
                    result['heading_deg'] = heading
            x,y,z = raw[1]
            result['gravity_tilt_deg'] = round(math.degrees(math.atan2(math.hypot(x,y),z)),2)
        return result

    def level_status(self, now):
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

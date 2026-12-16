"""Deck-only audio. No audio operation sends commands to the robot."""
from pathlib import Path
import math
import re

FILES = {'daf':'daf-error.mp3', 'bmw':'bmw-bong.mp3', 'fall':'spongebob-fail.mp3',
         'stall':'daf-red-severe-error-sound-effect.mp3'}
DIRECTIONS = ('straight','reverse','left','right')
JOINTS = tuple(f'{leg}_{joint}' for leg in ('fr','fl','rr','rl') for joint in ('hip','knee'))
GAITS = tuple(f'gait_{i}' for i in range(1,47))
SPEED = ('limited','restored')
DELAY_RANGES = {'tilt_delay_s':(.1,3.), 'feedback_delay_s':(.1,10.)}
WARNINGS = (*SPEED,*JOINTS,'feedback','arm_limit','unstable','connection')
FAULTS = ('bus','watchdog','fault','imu','error','code','disconnected')
VOICES = ('heading','degrees','no_heading','hold','engaged','released','armed','disarmed','estop',
          'trot_stand','startup','shutdown','gait','script','connected',*DIRECTIONS,
          'disconnected','error','code','bus','watchdog','fault','imu',*'0123456789',*GAITS,*WARNINGS)
DEFAULTS = dict(enabled=True, speech=True, daf=True, bmw=True, stall=True, fall=True, daf_deg=20, tilt_delay_s=.1, feedback_delay_s=1.0,
                bmw_pct=50, bmw_turn_pct=50, bmw_turn=True)


class Mixer:
    def __init__(self):
        import pygame
        if not pygame.mixer.get_init():
            pygame.mixer.init()
        self.available = pygame.mixer.get_init
        base = Path(__file__).with_name('static')
        self.sounds = {k:pygame.mixer.Sound(str(base / path)) for k,path in FILES.items()}
        self.channels = {k:pygame.mixer.Channel(i) for i,k in enumerate(FILES)}

        self.preview_channel = pygame.mixer.Channel(len(FILES)+1)
        self.voice = pygame.mixer.Channel(len(FILES))
        self.warning = pygame.mixer.Sound(buffer=self.sounds['stall'].get_raw())
        self.warning.set_volume(.30)
        self.pending = {}
        self.priority = 0
        for key in VOICES:
            self.sounds[key] = pygame.mixer.Sound(str(base / f'voice-{key}.mp3'))
            self.channels[key] = self.voice

    def heading(self, degrees):
        import pygame
        if self.available():
            keys = ('heading',*f'{degrees:03d}','degrees')
            data = b''.join(self.sounds[key].get_raw() for key in keys)
            self._voice('heading',pygame.mixer.Sound(buffer=data))

    def error_code(self, digits):
        import pygame
        if self.available():
            data = b''.join(self.sounds[key].get_raw() for key in ('code',*digits))
            self._voice('code', pygame.mixer.Sound(buffer=data))

    def preview(self, key):
        if self.available():
            self.preview_channel.play(self.sounds[key])

    def stop_preview(self):
        if self.available():
            self.preview_channel.stop()

    def _voice(self, key, sound, warning=False):
        # Faults and tipping take precedence over ordinary tracking notices.
        if key == 'estop':
            priority = 5
        elif key in FAULTS:
            priority = 4
        elif key in ('unstable','connection'):
            priority = 3
        elif key in WARNINGS:
            priority = 2
        else:
            priority = 1 if key in GAITS or key in ('heading','no_heading') else 0
        if self.voice.get_busy() and priority <= self.priority:
            if key in GAITS or key in WARNINGS:
                # Coalesce repeated changes while a more important cue plays.
                group = 'speed' if key in SPEED else 'gait' if key in GAITS else key
                self.pending[group] = (key,sound,warning)
                return
            if priority < self.priority and (key != 'disarmed' or self.priority >= 4):
                return
        if priority >= 4:
            self.pending.clear()
        self.priority = priority
        self.voice.play(sound)
        if warning:
            self.channels['stall'].play(self.warning)

    def clear_pending(self, *keys):
        if keys:
            for key in keys:
                self.pending.pop(key,None)
        else:
            self.pending.clear()

    def poll(self):
        if self.available() and self.pending and not self.voice.get_busy():
            self._voice(*self.pending.pop(next(iter(self.pending))))

    def play(self, key, loop=False, warning=False):
        if not self.available():
            return
        if key in FILES:
            self.channels[key].play(self.sounds[key], loops=-1 if loop else 0)
        else:
            self._voice(key,self.sounds[key],warning)

    def stop(self, key):
        if self.available():
            if key in VOICES:
                self.pending.clear()
            self.channels[key].stop()


class AudioNotices:
    def __init__(self, settings, mixer):
        self.mixer = mixer
        self.last_error = None
        self.last_fault = None
        self.settings = DEFAULTS.copy()
        if isinstance(settings,dict):
            for k,default in DEFAULTS.items():
                v = settings.get(k)
                if k in DELAY_RANGES:
                    low,high = DELAY_RANGES[k]
                    if type(v) in (int,float) and low <= v <= high:
                        self.settings[k] = float(v)
                    continue
                low,high = (5,55) if k=="daf_deg" else (0,100)
                if type(v) is type(default) and (type(v) is bool or low <= v <= high):
                    self.settings[k] = v
        if isinstance(settings,dict):
            for key,source in [('bmw_turn','bmw'),('bmw_turn_pct','bmw_pct')]:
                if key not in settings:
                    self.settings[key] = self.settings[source]
        self.last = None
        self.level_since = self.tilt_since = None
        self.warning_since = None
        self.ready = False
        self.looping = self.chimed = False
        self.direction = None

        self.last_angle = None
        self.previous = None
        self.heading_sample = None
        self.next_connection_warning = 0.
        self.reset_tracking()

    def reset_tracking(self):
        self.limited = False
        self.missing_since = {}
        self.feedback_announced = self.outside = False
        self.joints = set()
        self.stalled = False
        self.alert_count = None

    def report_heading(self, now):
        if not self.mixer or not self.settings['enabled'] or not self.settings['speech']:
            return
        if self.heading_sample and 0 <= now-self.heading_sample[0] <= .45:
            self.mixer.heading(self.heading_sample[1])
        else:
            self.speak('no_heading')

    def gait(self, title):
        number = re.match(r'^(\d+)\b',title)
        key = f'gait_{int(number[1])}' if number else 'gait'
        self.speak(key if key in GAITS else 'gait')

    def speak(self, key):
        if self.mixer and self.settings['enabled'] and self.settings['speech']:
            self.mixer.play(key)

    def error(self, message, now):
        if not self.mixer or not self.settings['enabled'] or not self.settings['speech']:
            return
        match = re.search(r'\b(?:winerror|errno|error(?:\s+code)?|code)\s*[:#=]?\s*(\d{1,6})\b',str(message),re.I)
        digits = match.group(1) if match else None
        key = digits or str(message)
        if self.last_error and self.last_error[0] == key and now-self.last_error[1] < 5.:
            return
        self.last_error = key,now
        if digits:
            self.mixer.error_code(digits)
        else:
            self.speak('error')

    def announce(self, state):
        # A pump pause keeps the valve latched. Announce release only on vent.
        armed = bool(state.get('armed'))
        stopped = bool(state.get('estop'))
        outputs = state.get('outputs',{})
        old = self.previous
        gripping = state.get('grip_active', outputs.get('valve') and
                             (outputs.get('pump') or (old and old[2])))
        self.previous = armed, stopped, bool(armed and gripping)
        fault = {'hardware_fault':'fault','watchdog_timeout':'watchdog'}.get(state.get('state'))
        if not fault and state.get('bus_ready') is False:
            fault = 'bus'
        if not fault and state.get('imu',{}).get('state','').startswith('IMU offline'):
            fault = 'imu'
        new_fault = fault and fault != self.last_fault
        self.last_fault = fault
        if stopped and old and not old[1]:
            self.speak('estop')
        elif new_fault:
            self.speak(fault)
        elif old is None:
            return
        elif armed != old[0] and not stopped:
            self.speak('armed' if armed else 'disarmed')
        elif armed and not stopped and self.previous[2] != old[2]:
            self.speak('engaged' if gripping else 'released')

    def silence(self, reset_voice=True):
        if reset_voice:
            self.heading_sample = None
            self.previous = None
            self.last_fault = None
            if self.mixer:
                self.mixer.stop_preview()
                self.mixer.stop('hold')  # All speech shares one channel.
        self.reset_tracking()
        if self.mixer:
            self.mixer.clear_pending()
        self.last_angle = None
        if self.mixer:
            for key in FILES:
                self.mixer.stop(key)
        self.last = self.level_since = self.tilt_since = None
        self.warning_since = None
        self.ready = self.looping = self.chimed = False
        self.direction = None

    def expire(self, now):
        if self.last is not None:
            age = now-self.last
            if age > .65:
                # Let the connection notice finish while stopping stale loops.
                self.silence(reset_voice=False)
                self.previous = self.last_fault = None
            if age > .45 and now >= self.next_connection_warning:
                self.next_connection_warning = now+5.
                self.speak('connection')
        if self.mixer:
            self.mixer.poll()

    def update(self, state, now):
        self.expire(now)
        cfg = self.settings
        heading = state.get('imu',{}).get('heading_deg')
        self.heading_sample = (now,heading) if type(heading) is int and 0 <= heading < 360 else None
        self.announce(state)
        if not self.mixer or not cfg['enabled'] or not state.get('armed') or state.get('estop'):
            if self.last is not None:
                self.silence(reset_voice=False)
            return
        self.last = now
        tracking = state.get('tracking',{})
        count = tracking.get('alert_count')
        recent = (tracking.get('recent_alert') and self.alert_count is not None
                  and count != self.alert_count)
        self.alert_count = count
        limited = tracking['factor'] < 1. if 'factor' in tracking else self.limited
        stalled = bool(tracking.get('suspected_stalls') or tracking.get('fault')
                       or tracking.get('warning') or limited)
        if limited != self.limited and (limited or not tracking.get('fault')):
            self.limited = limited
            if cfg['speech']:
                self.mixer.play('limited' if limited else 'restored',warning=cfg['stall'])
            elif cfg['stall']:
                self.mixer.play('stall')
        elif cfg['stall'] and not limited and (recent or (stalled and not self.stalled)):
            self.mixer.play('stall')
        self.stalled = stalled

        joints = set(tracking.get('suspected_stalls',()))
        # Adaptive slowdowns also increment alert_count without a stall.
        if recent and tracking.get('mode') in ('warning','stop'):
            joints.add(tracking['recent_alert'])
        if self.joints - joints:
            self.mixer.clear_pending(*(self.joints - joints))
        for joint in sorted(joints.difference(self.joints)):
            if joint in JOINTS:
                self.speak(joint)
        self.joints = joints
        # A succession of brief misses on different joints isn't a continuous loss.
        self.missing_since = {joint:self.missing_since.get(joint,now)
                              for joint in tracking.get('missing',())}
        prolonged = any(now-start >= cfg['feedback_delay_s']
                        for start in self.missing_since.values())
        if prolonged and not self.feedback_announced:
            self.speak('feedback')
            self.feedback_announced = True
        elif self.feedback_announced and not prolonged:
            self.mixer.clear_pending('feedback')
            self.feedback_announced = False
        positions = state.get('positions',{})
        outside = any(name in positions and not math.radians(low) <= positions[name] <= math.radians(high)
                      for name,(low,high) in state.get('arm_limits_deg',{}).items())
        if outside and not self.outside:
            self.speak('arm_limit')
        elif self.outside and not outside:
            self.mixer.clear_pending('arm_limit')
        self.outside = outside

        # Require a settled walking orientation before accepting a sustained tip.
        # The raw gravity angle remains available beyond the leveling cutoff.
        tilt = state.get('imu',{}).get('gravity_tilt_deg')
        rate = state.get('requested_gait_rate',state.get('gait_rate',0.))
        direction = state.get('drive_direction') if rate else None
        turning = direction in ('left','right')
        changed_axis = turning != (self.direction in ('left','right'))
        if direction in DIRECTIONS and direction != self.direction:
            self.speak(direction)
        self.direction = direction
        key = 'bmw_turn' if turning else 'bmw'
        above = cfg[key] and rate > 0 and rate >= cfg[key+'_pct']/100
        if above and (changed_axis or not self.chimed):
            self.mixer.play('bmw')
        self.chimed = above

        # An invalid acceleration frame isn't evidence of recovery or a fall.
        if self.last_angle is not None and now-self.last_angle > .45:
            self.level_since = self.warning_since = self.tilt_since = None
            if self.looping:
                self.mixer.stop('daf')
                self.mixer.clear_pending('unstable')
                self.looping = False
        if tilt is None:
            return
        self.last_angle = now
        if tilt < 25:
            if self.level_since is None:
                self.level_since = now
            if now-self.level_since >= .4:
                self.ready = True
        else:
            self.level_since = None
        fallen = False
        if self.ready and tilt >= 60:
            if self.tilt_since is None:
                self.tilt_since = now
            if now-self.tilt_since >= .4:
                self.warning_since = None
                self.ready = False
                fallen = True
        else:
            self.tilt_since = None

        # Suppress transient jolts. A two-degree release band prevents chatter.
        loop = False
        # Only the fall jingle needs a prior level baseline. Allow a tip
        # warning when already leaning at arm time, but don't repeat after a fall.
        if cfg['daf'] and (self.ready or tilt < 60):
            if self.looping:
                loop = tilt > cfg['daf_deg']-2
            elif tilt > cfg['daf_deg']:
                if self.warning_since is None:
                    self.warning_since = now
                loop = now-self.warning_since >= cfg['tilt_delay_s']
            else:
                self.warning_since = None
        else:
            self.warning_since = None
        if loop != self.looping:
            if loop:
                self.mixer.play('daf',loop=True)
                if cfg['stall'] and cfg['speech']:
                    self.mixer.play('unstable',warning=True)
            else:
                self.mixer.stop('daf')
                self.mixer.clear_pending('unstable')
            self.looping = loop
            self.warning_since = None
        if fallen and cfg['fall']:
            self.mixer.stop('bmw')
            self.mixer.play('fall')

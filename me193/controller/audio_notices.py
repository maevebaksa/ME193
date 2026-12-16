"""Deck-only audio. No audio operation sends commands to the robot."""
from pathlib import Path
import re

FILES = {'daf':'daf-error.mp3', 'bmw':'bmw-bong.mp3', 'fall':'spongebob-fail.mp3',
         'stall':'daf-red-severe-error-sound-effect.mp3'}
DIRECTIONS = ('straight','reverse','left','right')
VOICES = ('hold','engaged','released','armed','disarmed','estop',
          'trot_stand','startup','shutdown','gait','script','connected',*DIRECTIONS,
          'disconnected','error','code','bus','watchdog','fault','imu',*'0123456789')
DEFAULTS = dict(enabled=True, speech=True, daf=True, bmw=True, stall=True, fall=True, daf_deg=15, bmw_pct=50, bmw_turn_pct=50, bmw_turn=True)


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
        voice = pygame.mixer.Channel(len(FILES))
        for key in VOICES:
            self.sounds[key] = pygame.mixer.Sound(str(base / f'voice-{key}.mp3'))
            self.channels[key] = voice

    def error_code(self, digits):
        import pygame
        if self.available():
            data = b''.join(self.sounds[key].get_raw() for key in ('code',*digits))
            self.channels['code'].play(pygame.mixer.Sound(buffer=data))

    def preview(self, key):
        if self.available():
            self.preview_channel.play(self.sounds[key])

    def stop_preview(self):
        if self.available():
            self.preview_channel.stop()

    def play(self, key, loop=False):
        if self.available():
            self.channels[key].play(self.sounds[key], loops=-1 if loop else 0)

    def stop(self, key):
        if self.available():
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
                low,high = (5,55) if k=="daf_deg" else (0,100)
                if type(v) is type(default) and (type(v) is bool or low <= v <= high):
                    self.settings[k] = v
        self.stalled = False
        if isinstance(settings,dict):
            for key,source in [('bmw_turn','bmw'),('bmw_turn_pct','bmw_pct')]:
                if key not in settings:
                    self.settings[key] = self.settings[source]
        self.alert_count = None
        self.last = None
        self.level_since = self.tilt_since = None
        self.warning_since = None
        self.ready = False
        self.looping = self.chimed = False
        self.direction = None

        self.last_angle = None
        self.previous = None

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
            self.previous = None
            self.last_fault = None
            self.alert_count = None
            self.stalled = False
            if self.mixer:
                self.mixer.stop_preview()
                self.mixer.stop('hold')  # All speech shares one channel.
        self.last_angle = None
        if self.mixer:
            for key in FILES:
                self.mixer.stop(key)
        self.last = self.level_since = self.tilt_since = None
        self.warning_since = None
        self.ready = self.looping = self.chimed = False
        self.direction = None

    def expire(self, now):
        if self.last is not None and now-self.last > .65:
            self.silence()

    def update(self, state, now):
        self.expire(now)
        cfg = self.settings
        self.announce(state)
        if not state.get('armed'):
            self.stalled = False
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
        stalled = bool(tracking.get('suspected_stalls') or tracking.get('fault')
                       or tracking.get('warning') or tracking.get('factor',1.) < 1.)
        if cfg['stall'] and (recent or (stalled and not self.stalled)):
            self.mixer.play('stall')
        self.stalled = stalled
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
                loop = now-self.warning_since >= .1
            else:
                self.warning_since = None
        else:
            self.warning_since = None
        if loop != self.looping:
            if loop:
                self.mixer.play('daf',loop=True)
            else:
                self.mixer.stop('daf')
            self.looping = loop
            self.warning_since = None
        if fallen and cfg['fall']:
            self.mixer.stop('bmw')
            self.mixer.play('fall')

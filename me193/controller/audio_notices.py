"""Deck-only audio. No audio operation sends commands to the robot."""
from pathlib import Path

FILES = {'daf':'daf-error.mp3', 'bmw':'bmw-bong.mp3', 'fall':'spongebob-fail.mp3',
         'stall':'daf-red-severe-error-sound-effect.mp3'}
DEFAULTS = dict(enabled=True, daf=True, bmw=True, stall=True, fall=True, daf_deg=15, bmw_pct=50)


class Mixer:
    def __init__(self):
        import pygame
        if not pygame.mixer.get_init():
            pygame.mixer.init()
        base = Path(__file__).with_name('static')
        self.sounds = {k:pygame.mixer.Sound(str(base / path)) for k,path in FILES.items()}
        self.channels = {k:pygame.mixer.Channel(i) for i,k in enumerate(FILES)}

    def play(self, key, loop=False):
        self.channels[key].play(self.sounds[key], loops=-1 if loop else 0)

    def stop(self, key):
        self.channels[key].stop()


class AudioNotices:
    def __init__(self, settings, mixer):
        self.mixer = mixer
        self.settings = DEFAULTS.copy()
        if isinstance(settings,dict):
            for k,default in DEFAULTS.items():
                v = settings.get(k)
                low,high = (5,55) if k=="daf_deg" else (0,100)
                if type(v) is type(default) and (type(v) is bool or low <= v <= high):
                    self.settings[k] = v
        self.stalled = False
        self.last = None
        self.level_since = self.tilt_since = None
        self.warning_since = None
        self.ready = False
        self.looping = self.chimed = False

    def silence(self):
        if self.mixer:
            for key in FILES:
                self.mixer.stop(key)
        self.last = self.level_since = self.tilt_since = None
        self.warning_since = None
        self.ready = self.looping = self.chimed = False

    def expire(self, now):
        if self.last is not None and now-self.last > .65:
            self.silence()

    def update(self, state, now):
        self.expire(now)
        cfg = self.settings
        if not state.get('armed'):
            self.stalled = False
        if not self.mixer or not cfg['enabled'] or not state.get('armed') or state.get('estop'):
            if self.last is not None:
                self.silence()
            return
        self.last = now
        stalled = bool(state.get('tracking',{}).get('suspected_stalls'))
        if cfg['stall'] and stalled and not self.stalled:
            self.mixer.play('stall')
        self.stalled = stalled
        # Require a settled walking orientation before accepting a sustained tip.
        # The raw gravity angle remains available beyond the leveling cutoff.
        tilt = state.get('imu',{}).get('gravity_tilt_deg')
        if tilt is not None and tilt < 25:
            if self.level_since is None:
                self.level_since = now
            if now-self.level_since >= .4:
                self.ready = True
        else:
            self.level_since = None
        fallen = False
        if self.ready and tilt is not None and tilt >= 60:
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
        if self.ready and cfg['daf'] and tilt is not None:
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
        # Compare the pre-watchdog command, independent of tracking slowdowns.
        rate = state.get('requested_gait_rate',0.)
        above = cfg['bmw'] and rate > cfg['bmw_pct']/100
        if above and not self.chimed and not fallen:
            self.mixer.play('bmw')
        self.chimed = above

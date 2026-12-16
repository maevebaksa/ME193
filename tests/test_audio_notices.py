import json
from unittest.mock import Mock, call
import pytest
from me193.controller.audio_notices import AudioNotices, FILES, VOICES
from me193.robot.imu import Reader
from me193.robot.leg_tracking import LegTracking


def state(rate=0.,tilt=0.,armed=True):
    return dict(armed=armed,requested_gait_rate=rate,gait_rate=rate/2,
                imu=dict(gravity_tilt_deg=tilt,strength='off'))


def test_bmw_after_cap_only_on_crossing():
    m=Mock()
    n=AudioNotices({'bmw_pct':63},m)
    for i,rate in enumerate([.63,.64,.8,.64,.62,.7]):
        n.update(state(rate),i*.1)
    assert m.play.call_args_list==[call('bmw'),call('bmw')]


def test_tip_then_fall_once_then_recover():
    m=Mock()
    n=AudioNotices({'daf_deg':12},m)
    for i,angle in enumerate([70,70,70,70,0,0,0,14,16,14,11,9,15,18,72,73,75,80,80,80]):
        n.update(state(tilt=angle),i*.25)
    assert m.play.call_args_list==[call('daf',loop=True),call('unstable',warning=True)]*2+[call('fall')]
    assert m.stop.call_args_list.count(call('daf'))==2
    assert not n.looping
    n.update(state(tilt=80),5.)
    assert m.play.call_count==5


@pytest.mark.parametrize('mode',LegTracking.MODES)
def test_stall_one_shot_and_recovery(mode):
    t=LegTracking(None,{})
    t.mode=mode
    m=Mock()
    n=AudioNotices({},m)
    for i,error in enumerate([19,20,4,18,18,18,20,22,9,18,20,22,5,19,19,19]):
        now=i*.12
        t.observe('fr_knee',error,now)
        n.update(dict(state(),tracking=t.status(now)),now)
        assert m.play.call_count==(0 if i<5 else 2 if i<15 else 4)
    assert m.play.call_args_list==[call('stall'),call('fr_knee')]*2


def test_offline_disarm_and_mute():
    m=Mock()
    n=AudioNotices({},m)
    for i,angle in enumerate([0,0,21,22,22]):
        n.update(state(tilt=angle),i*.25)
    assert n.looping
    n.expire(1.8)
    assert not n.looping
    n.update(state(1,armed=False),2.)
    n.settings['enabled']=False
    n.update(state(1),2.2)
    assert m.play.call_args_list==[call('daf',loop=True),call('unstable',warning=True),call('connection')]


def test_raw_gravity_without_correction_and_stale_rejection():
    reader=Reader([1,-2,-3])
    reader.track_gravity(0,(9.8,0,0))
    assert reader.status(.04)['gravity_tilt_deg']==90.
    reader.track_gravity(.09,(24,0,0))
    assert 'gravity_tilt_deg' not in reader.status(.1)
    reader.track_gravity(1,(0,0,-9.8))
    assert reader.status(1.)['gravity_tilt_deg']==180.


def test_packaged_audio_decodes(monkeypatch):
    pygame=pytest.importorskip('pygame')
    from me193.controller.audio_notices import Mixer
    monkeypatch.setenv('SDL_AUDIODRIVER','dummy')
    if pygame.mixer.get_init():
        pytest.skip('Do not override an existing audio session')
    try:
        m=Mixer()
        for key in (*FILES,*VOICES):
            assert m.sounds[key].get_length()>0
            m.play(key,loop=key=='daf')
            assert m.channels[key].get_busy()
            m.stop(key)
        for cue in ('limited','restored','unstable'):
            m.play(cue,warning=True)
            assert m.voice.get_sound() is m.sounds[cue]
            assert m.channels['stall'].get_sound() is m.warning
            assert .28 < m.warning.get_volume() < .32
            m.play('left')
            assert m.voice.get_sound() is m.sounds[cue]
            m.stop(cue)
        m.play('fault')
        m.play('right')
        assert m.voice.get_sound() is m.sounds['fault']
        m.play('limited',warning=True)
        assert m.voice.get_sound() is m.sounds['fault']
        m.voice.stop()
        m.poll()
        assert m.voice.get_sound() is m.sounds['limited']
        m.stop('limited')
        m.heading(9)
        assert m.voice.get_sound().get_raw()==b''.join(
            m.sounds[k].get_raw() for k in ('heading','0','0','9','degrees'))
        m.error_code('105')
        assert m.channels['code'].get_busy()
    finally:
        pygame.mixer.quit()


def test_missing_imu_frames_and_exact_speed_cap():
    m=Mock()
    n=AudioNotices({},m)
    for i,angle in enumerate([0,None,0,None,0,23,None,23,None,23]):
        n.update(state(.50,angle),i*.11)
    assert m.play.call_args_list==[call('bmw'),call('daf',loop=True),call('unstable',warning=True)]
    n.update(state(.5,None),1.52)
    assert not n.looping
    n.settings['speech']=False
    n.speak('hold')
    assert m.play.call_count==4


def test_tracking_slowdown_and_pause_are_one_episode():
    m=Mock()
    n=AudioNotices({},m)
    t=LegTracking(None,{})
    t.mode='adaptive'
    n.update(dict(state(),tracking=t.status(0)),0.)
    for i,error in enumerate([12,13,19,19,19],1):
        now=i*.12
        t.samples['fr_knee']=dict(time=now)
        t.observe('fr_knee',error,now)
        t.advance(.12)
        n.update(dict(state(),tracking=t.status(now)),now)
        assert m.play.call_count==int(i>=2)+int(i>=5)
    t.fault='fr_knee'
    n.update(dict(state(),tracking=t.status(.7)),.7)
    assert m.play.call_args_list==[call('limited',warning=True),call('fr_knee')]


def test_missed_stall_between_heartbeats():
    m=Mock()
    n=AudioNotices({},m)
    t=LegTracking(None,{})
    t.mode='warning'
    n.update(dict(state(),tracking=t.status(0)),0.)
    for i,error in enumerate([20,20,20,2]):
        t.observe('fr_knee',error,i*.04)
    assert not t.suspected_stalls
    for now in (.2,.4):
        n.update(dict(state(),tracking=t.status(now)),now)
    assert m.play.call_args_list==[call('stall'),call('fr_knee')]


def test_already_tilted_at_arm():
    m=Mock()
    n=AudioNotices({},m)
    n.update(state(tilt=32),0.)
    n.update(state(tilt=32),.4)
    assert m.play.call_args_list==[call('daf',loop=True),call('unstable',warning=True)]


def test_direction_speech_and_separate_thresholds():
    m=Mock()
    n=AudioNotices(dict(bmw_pct=45,bmw_turn_pct=70),m)
    for i,(direction,rate) in enumerate([('straight',.5),('straight',.5),('left',.5),
            ('left',.7),('right',.8),('straight',.5),('reverse',.5)]):
        n.update(dict(state(rate),drive_direction=direction),i*.1)
    assert m.play.call_args_list==[call('straight'),call('bmw'),call('left'),call('bmw'),
                                  call('right'),call('straight'),call('bmw'),call('reverse')]
    old=AudioNotices(dict(bmw=False,bmw_pct=72),m)
    assert not old.settings['bmw_turn'] and old.settings['bmw_turn_pct']==72


def test_numeric_and_plain_error_voice():
    m=Mock()
    n=AudioNotices({},m)
    n.error('[Errno 5] Input/output error',0.)
    n.error('Error code 5',.5)
    n.error('[WinError 10013]',1.)
    n.error('Check joint',2.)
    n.settings['speech']=False
    n.error('Error 6',3.)
    assert m.error_code.call_args_list==[call('5'),call('10013')]
    m.play.assert_called_once_with('error')


def test_reported_hardware_fault_once():
    m=Mock()
    n=AudioNotices({},m)
    for i,ready in enumerate([True,False,False,True,False]):
        n.update(dict(armed=False,bus_ready=ready),i*.2)
    assert m.play.call_args_list==[call('bus'),call('bus')]


@pytest.mark.parametrize('settings,expected',[
    ({},[call('limited',warning=True),call('restored',warning=True)]),
    ({'stall':False},[call('limited',warning=False),call('restored',warning=False)]),
    ({'speech':False},[call('stall'),call('stall')]),
    ({'enabled':False},[]),
])
def test_speed_transitions(settings,expected):
    m=Mock()
    n=AudioNotices(settings,m)
    for i,factor in enumerate([1.,.5,.25,None,.85,1.,1.]):
        tracking={} if factor is None else dict(factor=factor)
        n.update(dict(state(),tracking=tracking),i*.1)
    assert m.play.call_args_list==expected


def test_numbered_gait_and_armed_warnings():
    m=Mock()
    n=AudioNotices({},m)
    n.gait('26  Inverted wide D  >')
    n.gait('01  Supported crawl')
    for i,active in enumerate([False,True,True,False,True]):
        n.update(dict(state(),tracking=dict(missing=['fl_hip'] if active else []),
                      positions=dict(arm_l=1. if active else .25),
                      arm_limits_deg=dict(arm_l=[-30,30])),i*.1)
    assert m.play.call_args_list==[call('gait_26'),call('gait_1')]+[call('arm_limit')]*2


def test_connection_notice_is_rate_limited():
    m=Mock()
    n=AudioNotices({},m)
    n.update(state(),0.)
    n.expire(.4)
    m.play.assert_not_called()
    n.expire(.46)
    n.expire(.6)
    n.expire(.7)
    n.update(state(),1.)
    n.expire(1.5)
    m.play.assert_called_once_with('connection')


def test_heading_stale_and_muted():
    m=Mock()
    n=AudioNotices({},m)
    n.update(dict(armed=False,imu=dict(heading_deg=0)),1.)
    n.report_heading(1.1)
    n.report_heading(1.5)
    n.settings['speech']=False
    n.report_heading(1.6)
    m.heading.assert_called_once_with(0)
    m.play.assert_called_once_with('no_heading')


def test_feedback_needs_continuous_loss_on_one_joint():
    m=Mock()
    n=AudioNotices({},m)
    def update(t,*missing):
        n.update(dict(state(),tracking=dict(missing=list(missing))),t)
    for i in range(8):
        update(i*.25,'fl_hip' if i%2 else 'fr_knee')
    update(2.)
    for i in range(4):
        update(2.25+i*.25,'fr_knee')
    m.play.assert_not_called()
    update(3.25,'fr_knee')
    m.play.assert_called_once_with('feedback')
    for i in range(12):
        update(3.5+i*.25,'fr_knee','fl_hip')
    m.play.assert_called_once_with('feedback')
    update(6.5)
    m.clear_pending.assert_called_with('feedback')
    for i in range(5):
        update(6.75+i*.25,'fl_hip')
    assert m.play.call_args_list==[call('feedback')]*2


@pytest.mark.parametrize('settings',[{'stall':False},{'speech':False}])
def test_tilt_loop_without_standalone_speech(settings):
    m=Mock()
    n=AudioNotices(settings,m)
    n.update(state(tilt=30),0.)
    n.update(state(tilt=30),.4)
    m.play.assert_called_once_with('daf',loop=True)


@pytest.mark.parametrize('settings,threshold',[({'tilt_delay_s':.4},20),({'daf_deg':15,'tilt_delay_s':.4},15)])
def test_tilt_requires_sustained_lean_above_configured_angle(settings,threshold):
    m=Mock()
    n=AudioNotices(settings,m)
    for t,angle in [(0,threshold),(.4,threshold),(.5,26),(.8,26),(.9,threshold),
                    (1.,26),(1.2,26),(1.34,26)]:
        n.update(state(tilt=angle),t)
    m.play.assert_not_called()
    n.update(state(tilt=26),1.41)
    n.update(state(tilt=threshold-1),1.5)
    assert n.looping
    assert m.play.call_args_list==[call('daf',loop=True),call('unstable',warning=True)]
    n.update(state(tilt=threshold-2),1.6)
    assert not n.looping


def test_default_tilt_and_custom_feedback_delay():
    m=Mock()
    n=AudioNotices({'feedback_delay_s':.5},m)
    for t,angle in [(0,20),(.2,20),(.3,21),(.39,21)]:
        n.update(dict(state(tilt=angle),tracking={'missing':['fr_hip']}),t)
    m.play.assert_not_called()
    n.update(dict(state(tilt=21),tracking={'missing':['fr_hip']}),.41)
    assert m.play.call_args_list==[call('daf',loop=True),call('unstable',warning=True)]
    n.update(dict(state(tilt=21),tracking={'missing':['fr_hip']}),.51)
    m.play.assert_called_with('feedback')


def test_invalid_delays_fall_back_to_defaults():
    n=AudioNotices({'tilt_delay_s':True,'feedback_delay_s':-1},None)
    assert n.settings['tilt_delay_s']==.1 and n.settings['feedback_delay_s']==1.

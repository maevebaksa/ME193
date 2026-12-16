import json
from pathlib import Path

import pytest
from test_native_controller import app, window
from me193.gait_catalog import fingerprint, fixed_foot_catalog
from me193.robot.runtime import RobotRuntime
from me193.robot.standing import standing_pose, trot_stance

ROOT=Path(__file__).resolve().parents[1]
DIRECTORY=ROOT/'gaits/forward120'


def config():
    return json.loads((ROOT/'configs/robot-forward120.json').read_text())


def test_catalog_excludes_old_copies_and_bad_files(tmp_path):
    source=(DIRECTORY/'supported-crawl.json').read_bytes()
    (tmp_path/'supported-crawl.json').write_bytes(source)
    (tmp_path/'cached.json').write_bytes(source)
    (tmp_path/'manual-baseline.json').write_bytes(source)
    (tmp_path/'four-leg-speed.json').write_text('broken')
    (tmp_path/'passive-foot-crawl.json').write_bytes((DIRECTORY/'passive-foot-crawl.json').read_bytes())
    assert [label[:2] for label,g in fixed_foot_catalog(tmp_path,config())]==['01']


def test_pi_switch_and_one_cycle():
    c=config()
    now=[0.]
    gaits=[g for _,g in fixed_foot_catalog(DIRECTORY,c)]
    r=RobotRuntime(c,gaits,clock=lambda:now[0])
    gait=next(g for g in gaits if g['id']=='hardware-outward120-four-leg-fast')
    payload=dict(id=gait['id'],fingerprint=fingerprint(gait),run=False)
    r.dispatch('gait_run',payload)
    assert not r.armed and not r.steps and r.gait_id=='hardware-outward120-four-leg-fast'
    r.dispatch('arm',{})
    r.hardware.move(standing_pose(c))
    r.dispatch('manual',{'forward':1})
    r.dispatch('gait_run',dict(payload,run=True))
    assert not any(r.manual.values())
    for i in range(220):
        now[0]+=.02
        r.last_seen=now[0]
        r.tick()
        if i==100:
            assert r.step_command=='forward'
            assert r.hardware.positions['fr_knee']!=standing_pose(c)['fr_knee']
    assert r.step_command is None and not r.steps
    assert r.phase_time==pytest.approx(1/gait['frequency_hz'],abs=.006)
    with pytest.raises(ValueError):
        r.dispatch('gait_run',dict(payload,run=True,fingerprint='wrong'))
    assert not r.steps
    r.dispatch('gait_run',dict(payload,run=True))
    r.dispatch('manual',{})
    assert not r.steps
    r.dispatch('estop',{})
    with pytest.raises(ValueError):
        r.dispatch('gait_run',dict(payload,run=True))


def test_deck_tap_and_telemetry(window):
    from PySide6.QtWidgets import QPushButton
    w,b=window
    w.config=config()
    w.gait_dir=DIRECTORY
    w.reload_gaits()
    r=RobotRuntime(config(),w.gaits)
    r.dispatch('arm',{})
    w.active=True
    w.on_telemetry(r.telemetry())
    assert w.gait_choice.text().startswith('04')
    assert not any(g['id'].startswith('stationary-lift') for g in w.gaits)
    assert not b.calls
    for _ in range(2):
        w.gait_choice.click()
        panel=w.overlays[-1]
        next(x for x in panel.findChildren(QPushButton) if x.text().startswith('01 ')).click()
        kind,payload=b.calls[-1]
        assert kind=='gait_run' and payload['run'] and payload['id'].endswith('supported-crawl')
        r.dispatch(kind,payload)
        w.on_completed(kind,dict(telemetry=r.telemetry()))
        assert w.gait_choice.text().startswith('01') and w.pause_cycle.isVisible()
        b.calls.clear()
        w.reload_gaits()
        w.on_telemetry(r.telemetry())
        assert not b.calls
    w.gait_choice.setCurrentIndex(1)
    w.on_failed('gait_run','mismatch')
    assert w.gait_choice.text().startswith('01')
    r.dispatch('disarm',{})
    w.on_telemetry(r.telemetry())
    w.gait_choice.setCurrentIndex(w.gait_choice.findData('hardware-outward120-four-leg-fast'))
    assert b.calls[-1][1]['run'] is False


def test_deck_tracking_selector_confirms_pi_mode(window):
    w,b=window
    state={'tracking':{'mode':'stop','factor':1.}}
    w.on_telemetry(state)
    assert w.tracking_choice.currentData()=='stop' and w.tracking_choice.isEnabled()
    w.tracking_choice.setCurrentIndex(w.tracking_choice.findData('adaptive'))
    assert b.calls==[('tracking_mode',{'mode':'adaptive'})]
    assert w.tracking_choice.currentData()=='stop'
    w.on_telemetry({'tracking':{'mode':'adaptive','factor':.5,'limiting_joint':'fr_knee'}})
    assert w.tracking_choice.currentData()=='adaptive'
    assert '50%' in w.tracking_warning.text() and 'FR_KNEE' in w.tracking_warning.text()
    assert len(b.calls)==1


@pytest.mark.parametrize('count', [17, 18])
def test_last_page_back_to_full_page(window, app, tmp_path, count):
    from PySide6.QtWidgets import QPushButton
    w,b=window
    w.resize(1280,800)
    w.config=config()
    # Keep the short-page regression covered even when all 18 slots are filled.
    for _, gait in list(fixed_foot_catalog(DIRECTORY, w.config))[:count]:
        slug = gait['id'].removeprefix('hardware-outward120-')
        (tmp_path/(slug+'.json')).write_text(json.dumps(gait))
    w.gait_dir=tmp_path
    w.reload_gaits()
    r=RobotRuntime(config(),w.gaits)
    r.dispatch('gait_select',{'id':'hardware-outward120-low-roll'})
    r.dispatch('arm',{})
    w.active=True
    w.on_telemetry(r.telemetry())
    assert w.gait_choice.text().startswith('14')
    w.gait_choice.click()
    app.processEvents()
    dialog=w.overlays[-1]
    def arrow(label):
        return next(x for x in dialog.findChildren(QPushButton) if x.text()==label)
    def rows():
        return [dialog.content.itemAt(i).widget() for i in range(6)
                if dialog.content.itemAt(i).widget().isVisible()]
    last_page = len(w.gaits)-12
    assert last_page == count-12 and len(rows())==last_page
    if count == 18:
        assert rows()[-1].text().startswith('18')
    for step in ('<','>','<'):
        arrow(step).click()
        app.processEvents()
        assert len(rows())==(6 if step=='<' else last_page)
        assert dialog.scroll.verticalScrollBar().value()==0
        assert dialog.scroll.verticalScrollBar().maximum()==0
    assert [x.text()[:2] for x in rows()]==['07','08','09','10','11','12']
    assert not any(k=='gait_run' for k,p in b.calls)
    rows()[1].click()
    assert [p['id'] for k,p in b.calls if k=='gait_run']==['hardware-outward120-quick-trot']


def test_gait_list_refresh_cannot_run_another_row(window, app):
    w,b=window
    w.config=config()
    w.gait_dir=DIRECTORY
    w.reload_gaits()
    w.active=True
    w.gait_choice.click()
    app.processEvents()
    dialog=w.overlays[-1]
    w.available_gaits={g['id'] for g in w.gaits[1:]}
    w.reload_gaits()
    dialog.content.itemAt(0).widget().click()
    assert not w.overlays
    assert not any(k=='gait_run' for k,p in b.calls)

def test_inverted_selection_does_not_autoplay(window):
    w,b = window
    w.config=config()
    w.gait_dir=DIRECTORY
    w.reload_gaits()
    r=RobotRuntime(config(),w.gaits)
    r.dispatch('arm',{})
    w.active=True
    w.on_telemetry(r.telemetry())
    for slug in ('inverted-trot','inverted-d','inverted-fast','inverted-pivot'):
        gid='hardware-outward120-'+slug
        w.gait_choice.setCurrentIndex(w.gait_choice.findData(gid))
        kind,payload=b.calls[-1]
        assert kind=='gait_run' and payload['id']==gid and not payload['run']
        r.dispatch(kind,payload)
        w.on_completed(kind,dict(telemetry=r.telemetry()))
        assert not r.steps


def test_deck_pairs_walk_and_turn(window,app):
    w,b=window
    w.config=config()
    w.gait_dir=DIRECTORY
    w.reload_gaits()
    w.active=True
    now=[0.]
    r=RobotRuntime(config(),w.gaits,clock=lambda:now[0])
    r.dispatch('arm',{})
    w.on_telemetry(r.telemetry())
    def select(choice,slug):
        index=choice.findData('hardware-outward120-'+slug) if slug else 0
        assert index>=0 and choice.isEnabled()
        choice.setCurrentIndex(index)
        kind,payload=b.calls[-1]
        assert kind=='gait_run' and not payload['run']
        r.dispatch(kind,payload)
        w.on_completed(kind,dict(telemetry=r.telemetry()))
        assert not r.steps
    select(w.gait_choice,'inverted-d')
    assert len(w.pivot_choice.items)==12
    select(w.pivot_choice,'inverted-pivot')
    select(w.gait_choice,'inverted-fast')
    app.processEvents()
    assert w.gait_choice.text().startswith('22') and w.pivot_choice.text().startswith('23')
    assert w.pivot_choice.isVisible()
    assert w.pivot_choice.width()>=w.pivot_choice.fontMetrics().horizontalAdvance(w.pivot_choice.text())
    with pytest.raises(ValueError,match='Trot Stand'):
        r.dispatch('manual',{'turn':1.})
    def advance(count):
        for _ in range(count):
            now[0]+=.02
            r.last_seen=now[0]
            r.tick()
    r.dispatch('trot_stand',{})
    advance(255)
    for forward,turn,pivot in [(1,0,False),(.1,-1,True),(.7,.68,True),(-1,0,False),(0,1,True)]:
        w.send('manual',dict(forward=forward,turn=turn))
        assert b.calls[-1][1]['turn']==turn
        r.dispatch(*b.calls[-1])
        advance(35)
        assert r.driving_pivot==pivot and r.phase_time>0
        assert all(r.hardware.positions[l+'_knee']<0 for l in ('fl','fr','rl','rr'))
    select(w.gait_choice,'inverted-traction')
    select(w.pivot_choice,'inverted-tight')
    select(w.gait_choice,'inverted-wide')
    assert r.pivot_id.endswith('inverted-tight')
    select(w.gait_choice,'inverted-high')
    select(w.pivot_choice,'inverted-high-pivot')
    assert r.pivot_id.endswith('inverted-high-pivot')
    select(w.gait_choice,'inverted-long')
    select(w.pivot_choice,'inverted-arc')
    assert r.pivot_id.endswith('inverted-arc')
    select(w.gait_choice,'inverted-tucked')
    assert r.gait_id.endswith('inverted-tucked') and not r.steps
    select(w.right_pivot_choice,'inverted-sweep')
    select(w.pivot_choice,'inverted-low-sweep')
    assert r.pivot_for('left').endswith('inverted-low-sweep')
    assert r.pivot_for('right').endswith('inverted-sweep')
    select(w.right_pivot_choice,None)
    assert r.pivot_for('right')==r.pivot_for('left')
    select(w.pivot_choice,None)
    assert not r.turning_allowed() and not any(r.manual.values())


def test_pair_validation_and_script_timing():
    g=dict(fixed_foot_catalog(DIRECTORY,config()))
    r=RobotRuntime(config(),list(g.values()))
    walk=g['21  Inverted D']
    pivot=g['23  Inverted pivot']
    payload=dict(id=walk['id'],fingerprint=fingerprint(walk),pivot_id=pivot['id'],pivot_fingerprint=fingerprint(pivot))
    for bad in (dict(pivot_fingerprint='bad'),dict(pivot_id=walk['id'],pivot_fingerprint=fingerprint(walk)),
                dict(pivot_id=g['09  Pivot left']['id'],pivot_fingerprint=fingerprint(g['09  Pivot left']))):
        with pytest.raises(ValueError,match='pivot'):
            r.dispatch('gait_run',dict(payload,**bad))
        assert r.pivot_id is None
    r.dispatch('gait_run',payload)
    r.dispatch('arm',{})
    r.hardware.move(trot_stance(r.config,walk))
    r.inverted_ready=True
    r.dispatch('script',dict(steps=[dict(command='left',cycles=2)]))
    r.last_seen=r.clock()
    r.tick()
    assert r.step_remaining==pytest.approx(2*pivot['trajectory']['period_s']/r.gait_speed_scale)


def test_deck_imu_control(window):
    from test_native_controller import find_button
    w,b=window
    w.on_telemetry(dict(imu=dict(state='ready',strength='off',roll_deg=0.,pitch_deg=0.)))
    w.imu_button.click()
    find_button(w,'Low   1 mm').click()
    assert b.calls[-1]==('imu_correction',{'strength':'low'})


def test_deck_two_speed_controls(window,app):
    w,b=window
    w.on_telemetry(dict(gait_speed_scale=.5,turn_speed_scale=.5))
    app.processEvents()
    assert w.turn_speed_choice.isEnabled()
    assert w.turn_speed_choice.y()>=w.speed_choice.y()+w.speed_choice.height()
    assert w.width()==1280 and w.height()==800
    w.turn_speed_choice.setCurrentIndex(w.turn_speed_choice.findData(.75))
    w.on_telemetry(dict(gait_speed_scale=.5,turn_speed_scale=.5))
    w.apply_speed()
    assert b.calls[-1][0]=='manual'
    w.on_completed('stop_motion',{})
    assert b.calls[-1]==('gait_speed',dict(scale=.5,turn_scale=.75))
    w.on_completed('gait_speed',dict(telemetry=dict(gait_speed_scale=.5,turn_speed_scale=.75)))
    assert not w.motion_change_pending() and w.turn_speed_choice.currentData()==.75
    assert w.speed_choice.currentData()==.5 and w.turn_speed_choice.isEnabled()


@pytest.mark.parametrize('axis,sign,scale',[('turn',-1,.75),('turn',1,.75),('forward',1,.5),('forward',-1,.5)])
def test_paired_manual_speed_and_script_duration(axis,sign,scale):
    cfg=config()
    cfg.update(gait_speed_scale=.5,turn_speed_scale=.75)
    g=dict(fixed_foot_catalog(DIRECTORY,cfg))
    walk,pivot=g['26  Inverted wide D'],g['41  Inverted sweep pivot']
    now=[0.]
    r=RobotRuntime(cfg,[walk,pivot],clock=lambda:now[0])
    r.dispatch('gait_run',dict(id=walk['id'],fingerprint=fingerprint(walk),
                               pivot_id=pivot['id'],pivot_fingerprint=fingerprint(pivot)))
    r.dispatch('arm',{})
    r.hardware.move(trot_stance(cfg,walk))
    r.inverted_ready=True
    start=dict(r.hardware.positions)
    r.dispatch('manual',{axis:sign})
    now[0]=.02
    r.tick()
    direction=('right' if sign>0 else 'left') if axis=='turn' else ('straight' if sign>0 else 'reverse')
    assert r.telemetry()['drive_direction']==direction
    assert r.phase_time==pytest.approx(.02*scale)
    assert max(abs(v-start[k]) for k,v in r.hardware.positions.items())<=5*.02*scale+1e-9
    r.dispatch('manual',{axis:0})
    command=('right' if sign>0 else 'left') if axis=='turn' else ('forward' if sign>0 else 'backward')
    r.dispatch('script',dict(steps=[dict(command=command,cycles=2)]))
    r.tick()
    assert r.step_remaining==pytest.approx(1.2/scale)


def test_reboot_restores_walk_and_pivot_without_motion(tmp_path,monkeypatch):
    from scripts.configure_forward120 import convert_config
    cfg=config()
    bank=dict(fixed_foot_catalog(DIRECTORY,cfg))
    default=bank['04  Straight trot']
    walk=bank['26  Inverted wide D']
    pivot=bank['41  Inverted sweep pivot']
    path=tmp_path/'robot.local.json'
    def reboot(gaits):
        return RobotRuntime(convert_config(json.loads(path.read_text())),gaits,config_path=path)
    gaits=[default,walk,pivot]
    r=RobotRuntime(cfg,gaits,config_path=path)
    payload=dict(id=walk['id'],fingerprint=fingerprint(walk),pivot_id=pivot['id'],
                 pivot_fingerprint=fingerprint(pivot),run=False)
    r.dispatch('gait_run',payload)
    r=reboot(gaits)
    assert (r.telemetry()['gait'],r.telemetry()['pivot_id'])==(walk['id'],pivot['id'])
    assert not r.armed and not r.steps and not r.inverted_ready and not any(r.manual.values())
    missing=reboot([default,walk])
    assert missing.gait_id==walk['id'] and missing.pivot_id is None
    missing=reboot([default,pivot])
    assert missing.gait_id==default['id'] and missing.pivot_id is None
    with pytest.raises(ValueError):
        r.dispatch('gait_run',dict(payload,pivot_fingerprint='bad'))
    with monkeypatch.context() as m:
        def fail(*args):
            raise OSError('full')
        m.setattr(r,'save_config',fail)
        r.dispatch('gait_run',payload)  # identical selections need no write
        with pytest.raises(ValueError,match='Could not save gait selection'):
            r.dispatch('gait_select',dict(id=default['id']))
        assert (r.gait_id,r.pivot_id)==(walk['id'],pivot['id'])
    assert reboot(gaits).pivot_id==pivot['id']
    r.dispatch('gait_run',dict(id=walk['id'],fingerprint=fingerprint(walk)))
    assert reboot(gaits).pivot_id is None
    r.dispatch('gait_select',dict(id=default['id']))
    assert reboot(gaits).gait_id==default['id']


def test_split_turns_persist_and_route(tmp_path):
    bank = dict(fixed_foot_catalog(DIRECTORY,config()))
    walk = bank['26  Inverted wide D']
    left = bank['46  Inverted low sweep']
    right = bank['29  Inverted high pivot']
    path = tmp_path/'robot.json'
    now = [0.]
    def boot(cfg):
        return RobotRuntime(cfg,[walk,left,right],clock=lambda:now[0],config_path=path)
    r = boot(dict(config(),gait_speed_scale=.5,turn_speed_scale=.5))
    payload = dict(id=walk['id'],fingerprint=fingerprint(walk),
                   pivot_id=left['id'],pivot_fingerprint=fingerprint(left),
                   right_pivot_id=right['id'],right_pivot_fingerprint=fingerprint(right))
    with pytest.raises(ValueError,match='pivot'):
        r.dispatch('gait_run',dict(payload,right_pivot_fingerprint='bad'))
    r.dispatch('gait_run',payload)
    r = boot(json.loads(path.read_text()))
    assert r.telemetry()['right_pivot_id']==right['id']
    r.dispatch('arm',{})
    r.hardware.move(trot_stance(r.config,walk))
    r.inverted_ready=True
    for sign, expected in [(-1,left),(1,right),(-1,left)]:
        r.dispatch('manual',dict(turn=sign))
        now[0]+=.02
        r.tick()
        assert r.active_pivot_id==expected['id']
        assert r.phase_time==pytest.approx(.01)
    r.dispatch('manual',dict(turn=0))
    r.dispatch('script',dict(steps=[dict(command='right',cycles=2)]))
    now[0]+=.02
    r.tick()
    assert r.active_pivot_id==right['id']
    assert r.step_remaining==pytest.approx(2*right['trajectory']['period_s']/.5)

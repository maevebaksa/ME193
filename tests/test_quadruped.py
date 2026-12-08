"""Independent four-leg CAD trajectory, runtime and transport checks."""
import asyncio
import copy
import json
import math
from pathlib import Path
import threading
from unittest.mock import patch

import numpy as np
import pytest

from me193.shared import LOGICAL_SERVO_IDS,sample_gait,validate_gait
from me193.sim.quadruped import make_quadruped_gait

ROOT=Path(__file__).resolve().parents[1]
LEGS=('fl','fr','rl','rr')


@pytest.fixture
def profile():return json.loads((ROOT/'models/cad_passive/profile.json').read_text())


@pytest.mark.parametrize('pattern',['crawl','trot'])
def test_all_eight_leg_joints_cycle_arms_fixed_and_envelopes_safe(profile,pattern):
    gait=make_quadruped_gait(profile,pattern=pattern,arm_pose={'arm_l':.1,'arm_r':-.1})
    assert gait['trajectory']['front_only'] is False
    assert set(gait['joints'])==set(LOGICAL_SERVO_IDS)
    assert all(gait['joints'][leg+'_'+part]['amplitude_rad']>1e-4 for leg in LEGS for part in ('hip','knee'))
    for command in ('forward','backward','left','right'):
        sampled=[]
        for t in np.linspace(0,2/gait['frequency_hz'],301):
            values=sample_gait(gait,float(t),command);sampled.append(values)
            assert values['arm_l']==.1 and values['arm_r']==-.1
            for name,value in values.items():
                assert profile['joints'][name]['min_rad']+.03-1e-10<=value<=profile['joints'][name]['max_rad']-.03+1e-10
        for leg in LEGS:
            for part in ('hip','knee'):assert np.ptp([s[leg+'_'+part] for s in sampled])>1e-4
    assert sample_gait(gait,0)==pytest.approx(sample_gait(gait,1/gait['frequency_hz']))
    invalid=copy.deepcopy(gait);invalid['trajectory']['front_only']=True
    with pytest.raises(ValueError,match='fixed'):validate_gait(invalid)


@pytest.mark.parametrize('pattern',['crawl','trot'])
def test_actual_mujoco_toes_match_four_cartesian_paths(profile,pattern):
    mj=pytest.importorskip('mujoco')
    model=mj.MjModel.from_xml_path(str(ROOT/'models/cad_passive/robot.xml'));data=mj.MjData(model)
    gait=make_quadruped_gait(profile,pattern=pattern,rear_stroke_scale=.8,rear_lift_scale=.7)
    phases={'crawl':{'fl':0.,'rr':.25,'fr':.5,'rl':.75},'trot':{'fl':0.,'rr':0.,'fr':.5,'rl':.5}}[pattern]
    duty=.8 if pattern=='crawl' else .6
    for frame in gait['trajectory']['frames']:
        for name,value in frame['positions'].items():data.qpos[model.jnt_qposadr[model.joint(name).id]]=value
        mj.mj_forward(model,data);recovery=0
        for leg in LEGS:
            cycle=(frame['phase']+phases[leg])%1
            center=np.array(gait['metadata']['toe_centers_m'][leg]);stroke=.035*(.8 if leg.startswith('r') else 1)
            if cycle<duty:
                u=cycle/duty;center[0]+=stroke*(.5-u*u*(3-2*u))
            else:
                recovery+=1;u=(cycle-duty)/(1-duty);center[0]+=stroke*(-.5+u*u*(3-2*u));center[2]+=.018*(.7 if leg.startswith('r') else 1)*math.sin(math.pi*u)**2
            np.testing.assert_allclose(data.site(leg+'_toe').xpos,center+model.body('base').pos,atol=1e-9)
        if pattern=='crawl':assert recovery<=1


@pytest.mark.parametrize('kwargs',[{'pattern':'unknown'},{'duty_factor':.7},{'rear_stroke_scale':0},
    {'rear_lift_scale':float('nan')},{'frame_count':256},{'toe_centers':{'rl':[0,1,0]}},
    {'arm_pose':{'arm_l':1.}},{'rear_x_m':.02,'stance_z_m':-.08}])
def test_invalid_or_unreachable_four_leg_paths_rejected(profile,kwargs):
    with pytest.raises(ValueError):make_quadruped_gait(profile,**kwargs)


@pytest.mark.parametrize('kwargs',[
    {'stance_profile':'triangle'}, {'phase_offsets':{'fl':0}}, {'phase_offsets':[]},
    *[{'phase_offsets':dict(fl=value,fr=.25,rl=.5,rr=.75)} for value in (True,float('nan'),-1,1,'0')],
    *[{key:value} for key,value in (('weight_shift_x_m',.061),('weight_shift_roll_rad',.151),
        ('weight_shift_lead_cycles',.251),('weight_shift_x_m',True),
        ('weight_shift_roll_rad',float('inf')),('weight_shift_lead_cycles',float('nan')))]] )
def test_new_planning_options_reject_invalid_inputs(profile,kwargs):
    with pytest.raises(ValueError):make_quadruped_gait(profile,**kwargs)


def test_new_default_options_preserve_published_numeric_trajectory():
    import inspect
    profile=json.loads((ROOT/'models/cad_bracket/profile.json').read_text())
    published=json.loads((ROOT/'gaits/cad-bracket/four-leg-fast.json').read_text())
    meta=published['metadata'];allowed=set(inspect.signature(make_quadruped_gait).parameters)
    kwargs={k:v for k,v in meta.items() if k in allowed}
    kwargs.update(frequency_hz=published['frequency_hz'],frame_count=len(published['trajectory']['frames']))
    generated=make_quadruped_gait(profile,**kwargs)
    # libm trigonometry can differ by a few ULPs on Windows and Linux.
    # Retain exact structure and nonnumeric fields; tolerate only roundoff.
    def assert_same(actual, expected):
        if isinstance(expected, dict):
            assert actual.keys()==expected.keys()
            for key in expected:assert_same(actual[key],expected[key])
        elif isinstance(expected, list):
            assert len(actual)==len(expected)
            for a,b in zip(actual,expected):assert_same(a,b)
        elif isinstance(expected, float):
            assert actual==pytest.approx(expected,rel=0,abs=1e-12)
        else:
            assert actual==expected
    assert_same(generated['trajectory'],published['trajectory'])
    assert_same(generated['joints'],published['joints'])


def test_linear_stance_and_cubic_recovery_have_matching_endpoint_velocity(profile):
    from me193.cad.kinematics import fk
    gait=make_quadruped_gait(profile,stance_profile='linear',frame_count=100)
    rows=gait['trajectory']['frames'];period=gait['trajectory']['period_s']
    for leg in LEGS:
        phase=gait['metadata']['leg_phase_cycles'][leg]
        cycle=np.array([(f['phase']+phase)%1 for f in rows])
        x=np.array([fk(profile,leg,f['positions'][leg+'_hip'],f['positions'][leg+'_knee'])[0] for f in rows])
        stance=cycle<.8;line=np.polyfit(cycle[stance],x[stance],1)
        np.testing.assert_allclose(np.polyval(line,cycle[stance]),x[stance],atol=1e-10)
        assert line[0]==pytest.approx(-.035/.8,abs=1e-9)
        recovery=~stance;u=(cycle[recovery]-.8)/.2
        polynomial=np.polyfit(u,x[recovery],3);derivative=np.polyder(polynomial)
        assert np.polyval(derivative,0)/.2==pytest.approx(line[0],abs=1e-8)
        assert np.polyval(derivative,1)/.2==pytest.approx(line[0],abs=1e-8)
    for name in gait['joints']:
        assert abs(sample_gait(gait,period-1e-8)[name]-sample_gait(gait,1e-8)[name])<1e-6


def test_weight_transfer_offsets_are_actual_fk_targets_with_fixed_arm(profile):
    from me193.cad.kinematics import fk
    phases={'fl':.12,'fr':.41,'rl':.79,'rr':.01}
    common=dict(stance_profile='linear',phase_offsets=phases,arm_pose={'arm_l':-.3,'arm_r':-.3})
    baseline=make_quadruped_gait(profile,**common)
    shifted=make_quadruped_gait(profile,weight_shift_x_m=.004,weight_shift_roll_rad=.02,weight_shift_lead_cycles=.07,**common)
    for original,frame in zip(baseline['trajectory']['frames'],shifted['trajectory']['frames']):
        phase=frame['phase'];weights={leg:math.exp(4*(math.cos(2*math.pi*(phase-(.9-phases[leg])+.07))-1)) for leg in LEGS}
        normalizer=sum(weights.values())
        shift=.004*sum(w*(1 if leg.startswith('r') else -1) for leg,w in weights.items())/normalizer
        roll=.02*sum(w*(1 if leg.endswith('l') else -1) for leg,w in weights.items())/normalizer
        assert set(frame['positions'])==set(LOGICAL_SERVO_IDS)
        assert frame['positions']['arm_l']==frame['positions']['arm_r']==-.3
        for leg in LEGS:
            old=fk(profile,leg,original['positions'][leg+'_hip'],original['positions'][leg+'_knee'])
            new=fk(profile,leg,frame['positions'][leg+'_hip'],frame['positions'][leg+'_knee'])
            np.testing.assert_allclose(new-old,[-shift,0,-roll*old[1]],atol=1e-9)


def test_runtime_slews_all_eight_and_preserves_manual_arm(profile):
    from me193.robot.runtime import RobotRuntime
    config=json.loads((ROOT/'configs/robot-cad.json').read_text());gait=make_quadruped_gait(profile)
    config['default_gait']=gait['id'];config['model_id']=profile['model_id'];now=[0.]
    runtime=RobotRuntime(config,[gait],clock=lambda:now[0]);runtime.dispatch('arm',{})
    runtime.dispatch('servo',{'joint':'arm_l','position_rad':.15})
    runtime.dispatch('manual',{'forward':1});previous=dict(runtime.hardware.positions);samples=[]
    for i in range(400):
        now[0]+=.02;runtime.last_seen=now[0];runtime.tick();values=dict(runtime.hardware.positions)
        assert all(abs(values[n]-previous[n])<=.02000001 for n in values)
        assert values['arm_l']==.15 and values['arm_r']==0
        if i>100:samples.append(values)
        previous=values
    for leg in LEGS:
        for part in ('hip','knee'):assert np.ptp([v[leg+'_'+part] for v in samples])>1e-3


@pytest.mark.parametrize('published',[False,True,'bracket'],ids=['generated','published-passive','published-bracket'])
def test_four_leg_release_download_and_actual_udp(profile,tmp_path,published):
    from me193.controller.server import RobotClient
    from me193.robot.runtime import RobotRuntime,UDPProtocol
    from me193.updates import build_bundle,download_gaits
    gait=json.loads((ROOT/('gaits/cad-bracket/four-leg-fast.json' if published=='bracket' else 'gaits/cad-passive/four-leg-fast.json')).read_text()) if published else make_quadruped_gait(profile)
    source=tmp_path/'four-leg.json';source.write_text(json.dumps(gait))
    release=tmp_path/'release';build_bundle([ROOT/'gaits/demo-trot.json'],release,additional_paths=[ROOT/'gaits/cad/forward.json',source])
    assets={p.name:'https://github.com/a/b/releases/download/test/'+p.name for p in release.glob('*.json')}
    with patch('me193.updates.check_release',return_value={'assets':assets}),patch('me193.updates._get',side_effect=lambda url:(release/url.rsplit('/',1)[1]).read_bytes()):
        files=download_gaits('a/b',tmp_path/'download',gait['model_id'])
    downloaded={v['id']:v for p in files for v in [json.loads(p.read_text())]}
    assert downloaded[gait['id']]==gait and 'cad-forward-best' not in downloaded
    envelope=dict(version=1,id='a'*32,seq=1234567890123456,type='gait_upload',payload={'gait':gait},token='test')
    assert len(json.dumps(envelope).encode())<60000
    config=json.loads((ROOT/('configs/robot-cad-bracket.json' if published=='bracket' else 'configs/robot-cad-passive.json')).read_text());runtime=RobotRuntime(config,[],token='test',gait_dir=tmp_path/'robot')
    loop=asyncio.new_event_loop();ready=threading.Event();state={}
    def worker():
        asyncio.set_event_loop(loop)
        async def start():
            state['transport'],_=await loop.create_datagram_endpoint(lambda:UDPProtocol(runtime),local_addr=('127.0.0.1',0));ready.set()
        loop.run_until_complete(start());loop.run_forever();loop.close()
    thread=threading.Thread(target=worker,daemon=True);thread.start()
    try:
        assert ready.wait(3)
        client=RobotClient('127.0.0.1',state['transport'].get_extra_info('sockname')[1],'test',timeout=1)
        assert client.command('gait_upload',{'gait':downloaded[gait['id']]})['ok']
        assert client.command('gait_select',{'id':gait['id']})['ok']
        assert runtime.gaits[gait['id']]['trajectory']['front_only'] is False
        assert client.command('arm')['ok'] and client.command('manual',{'forward':1})['ok']
        assert client.command('disarm')['ok']
    finally:
        if 'transport' in state:loop.call_soon_threadsafe(state['transport'].close)
        loop.call_soon_threadsafe(loop.stop);thread.join(3);runtime.stop()


def test_published_passive_gait_config_and_startup_match_certified_trial():
    from me193.robot.runtime import RobotRuntime
    gait=json.loads((ROOT/'gaits/cad-passive/four-leg-fast.json').read_text())
    reference=json.loads((ROOT/'artifacts/cad_quadruped_passive/fast09_60s/gait.json').read_text())
    config=json.loads((ROOT/'configs/robot-cad-passive.json').read_text())
    assert gait['id']==config['default_gait']=='passive-four-leg-fast'
    assert config['model_id']==gait['model_id']=='me193-cad-passive-v2'
    assert {n:s['id'] for n,s in config['joints'].items()}==LOGICAL_SERVO_IDS
    for key in ('schema_version','model_id','frequency_hz','joints','trajectory'):assert gait[key]==reference[key]
    initial=sample_gait(gait,0);assert config['home']==pytest.approx(initial)
    for action in ('startup','home'):
        script=config['scripts'][action]
        assert script[0]['positions']==pytest.approx(initial) and script[0]['duration_s']==3
    assert 'all four' in config['pad_setup'] and 'slippery rear' in config['pad_setup']
    now=[0.];runtime=RobotRuntime(config,[gait],clock=lambda:now[0]);runtime.dispatch('arm',{});runtime.dispatch('startup',{})
    for _ in range(160):now[0]+=.02;runtime.last_seen=now[0];runtime.tick()
    assert runtime.hardware.positions==pytest.approx(initial)


def test_final_bracket_gait_config_verified_rate_and_three_second_startup():
    from me193.robot.runtime import RobotRuntime
    gait=json.loads((ROOT/'gaits/cad-bracket/four-leg-fast.json').read_text())
    config=json.loads((ROOT/'configs/robot-cad-bracket.json').read_text())
    assert gait['id']==config['default_gait']=='bracket-four-leg-fast'
    assert gait['model_id']==config['model_id']=='me193-cad-bracket-v3'
    assert {n:s['id'] for n,s in config['joints'].items()}==LOGICAL_SERVO_IDS
    assert config['gait_slew_rad_s']==gait['metadata']['target_slew_rad_s']==3.
    for duration in (30,60):
        folder=ROOT/f'artifacts/cad_bracket_slew_search/upper_cap/cap_3.0_{duration}s'
        source=json.loads((folder/'gait.json').read_text());metrics=json.loads((folder/'metrics.json').read_text())
        for key in ('model_id','frequency_hz','joints','trajectory'):assert gait[key]==source[key]
        assert metrics['paddle_slew_rad_s']==gait['metadata']['target_slew_rad_s']
        assert metrics['feet_never_inverted'] is True
    initial=sample_gait(gait,0);assert config['home']==pytest.approx(initial)
    for action in ('startup','home'):
        assert config['scripts'][action][0]['positions']==pytest.approx(initial)
        assert config['scripts'][action][0]['duration_s']==3
    now=[0.];runtime=RobotRuntime(config,[gait],clock=lambda:now[0]);runtime.dispatch('arm',{});runtime.dispatch('startup',{})
    for _ in range(160):now[0]+=.02;runtime.last_seen=now[0];runtime.tick()
    assert runtime.hardware.positions==pytest.approx(initial)
    runtime.dispatch('manual',{'forward':1});previous=dict(runtime.hardware.positions);largest=0.
    for _ in range(150):
        now[0]+=.02;runtime.last_seen=now[0];runtime.tick()
        largest=max(largest,max(abs(runtime.hardware.positions[n]-previous[n]) for n in previous))
        assert all(abs(runtime.hardware.positions[n]-previous[n])<=.060000001 for n in previous)
        previous=dict(runtime.hardware.positions)
    assert largest==pytest.approx(.06)
    lower=copy.deepcopy(config);lower['gait_slew_rad_s']=2.
    with pytest.raises(ValueError,match='higher target slew'):RobotRuntime(lower,[gait])
    restricted=RobotRuntime(lower,[])
    with pytest.raises(ValueError,match='higher target slew'):restricted.dispatch('gait_upload',{'gait':gait})

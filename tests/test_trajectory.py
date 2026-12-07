"""Independent portable keyframe and simulation-measurement contract checks."""
import copy
import json
import math
from pathlib import Path

import pytest

from me193.shared import LOGICAL_SERVO_IDS, sample_gait, validate_gait
from me193.trajectory import sample_trajectory

ROOT=Path(__file__).resolve().parents[1]


def trajectory():
    joints={n:dict(offset_rad=0.,amplitude_rad=.2 if n.startswith(('fl_','fr_')) else 0.,phase_rad=0.) for n in LOGICAL_SERVO_IDS}
    frames=[dict(phase=i/4,positions={n:(.2*math.sin(i*math.pi/2) if n.startswith(('fl_','fr_')) else 0.) for n in joints}) for i in range(4)]
    return dict(schema_version=1,id='test-keyframes',name='Test keyframes',model_id='me193-cad-v1',frequency_hz=1.,joints=joints,
                trajectory=dict(period_s=1.,front_only=True,frames=frames))


def test_keyframe_interpolation_wrap_reverse_and_fixed_rear():
    gait=validate_gait(trajectory())
    assert sample_gait(gait,.125)['fl_hip']==pytest.approx(.1)
    assert sample_gait(gait,.875)['fl_hip']==pytest.approx(-.1)
    assert sample_gait(gait,-.125)==pytest.approx(sample_gait(gait,.875))
    for t in [i/113 for i in range(350)]:
        assert sample_gait(gait,t+1)==pytest.approx(sample_gait(gait,t))
        assert sample_gait(gait,t,'backward')==pytest.approx(sample_gait(gait,-t))
        for command in ('forward','backward','left','right'):
            values=sample_gait(gait,t,command)
            assert all(values[n]==0 for n in values if n.startswith(('rl_','rr_','arm_')))
            assert all(-.2<=v<=.2 for v in values.values())
    assert sample_gait(gait,.125,'left')['fl_hip']==pytest.approx(-.1)
    assert sample_gait(gait,.125,'left')['fr_hip']==pytest.approx(.1)


@pytest.mark.parametrize('mutation',[
    lambda g:g['trajectory'].update(period_s=2),
    lambda g:g['trajectory']['frames'][1].update(phase=0),
    lambda g:g['trajectory']['frames'][1]['positions'].update(fl_hip=.3),
    lambda g:g['trajectory']['frames'][1]['positions'].pop('arm_l'),
    lambda g:g['trajectory']['frames'][1]['positions'].update(fr_knee=float('nan')),
    lambda g:g.update(trajectory=[]),
    lambda g:g['trajectory']['frames'].__setitem__(1,[]),
])
def test_invalid_keyframe_contract_rejected(mutation):
    gait=trajectory();mutation(gait)
    with pytest.raises(ValueError):validate_gait(gait)


def test_front_only_rejects_rear_motion_even_inside_envelope():
    gait=trajectory();gait['joints']['rl_knee']['amplitude_rad']=.1
    gait['trajectory']['frames'][1]['positions']['rl_knee']=.05
    with pytest.raises(ValueError,match='fixed'):validate_gait(gait)


def test_mixed_paddle_keyframes_rejected():
    from me193.sim.paddle import make_paddle_gait
    profile=json.loads((ROOT/'models/cad/profile.json').read_text())
    gait=make_paddle_gait(profile);gait['trajectory']=trajectory()['trajectory']
    with pytest.raises(ValueError):validate_gait(gait)


def test_nonfinite_sampling_rejected():
    with pytest.raises(ValueError):sample_trajectory(trajectory(),float('nan'))
    with pytest.raises(ValueError):sample_trajectory(trajectory(),0,'unknown')


def test_keyframe_runtime_slew_and_all_motor_ids():
    from me193.robot.runtime import RobotRuntime
    config=json.loads((ROOT/'configs/robot-cad.json').read_text())
    assert {n:s['id'] for n,s in config['joints'].items()}==LOGICAL_SERVO_IDS
    now=[0.];runtime=RobotRuntime(config,[trajectory()],clock=lambda:now[0])
    runtime.dispatch('arm',{});runtime.dispatch('manual',{'forward':1})
    previous=dict(runtime.hardware.positions)
    for _ in range(100):
        now[0]+=.02;runtime.last_seen=now[0];runtime.tick()
        positions=dict(runtime.hardware.positions)
        assert set(positions)==set(LOGICAL_SERVO_IDS)
        assert all(abs(positions[n]-previous[n])<=.02000001 for n in positions)
        assert all(positions[n]==0 for n in positions if n.startswith(('rl_','rr_','arm_')))
        previous=positions


def test_phase_aligned_metrics_count_whole_cycles_and_keep_short_trials_honest():
    pytest.importorskip('mujoco')
    from me193.sim.runner import run_trial
    gait=trajectory()
    short=run_trial(gait,ROOT/'models/cad/robot.xml',duration=.4,settle=.1)
    assert short['completed_gait_cycles']==0
    assert short['phase_aligned_speed_m_s'] is None
    assert short['phase_aligned_base_speed_m_s'] is None
    long=run_trial(gait,ROOT/'models/cad/robot.xml',duration=2.4,settle=.1)
    assert long['completed_gait_cycles']==2
    assert long['control_period_s']==1
    assert abs(long['phase_aligned_end_time_s']-(.1+2))<=long['phase_alignment_tolerance_s']+.002
    assert math.isfinite(long['phase_aligned_speed_m_s'])
    assert math.isfinite(long['phase_aligned_base_speed_m_s'])
    assert long['speed_m_s']==pytest.approx((long['centroid_end_m'][0]-long['centroid_start_m'][0])/long['measured_interval_s'])
    assert long['control']=='cartesian_keyframes' and not long['hardware_validated']


def test_legacy_ik_period_uses_sampler_frequency_not_gait_frequency():
    pytest.importorskip('mujoco')
    from me193.sim.runner import run_trial
    gait=json.loads((ROOT/'gaits/demo-trot.json').read_text())
    gait['frequency_hz']=2.3
    result=run_trial(gait,ROOT/'models/robot.xml',duration=1.4,settle=.1,use_ik=True)
    assert result['control_period_s']==1 and result['completed_gait_cycles']==1


def test_cartesian_keyframes_actual_cad_stance_height_and_recovery():
    mj=pytest.importorskip('mujoco')
    from me193.sim.cartesian_paddle import make_cartesian_paddle
    from me193.sim.kinematics import LegKinematics
    profile=json.loads((ROOT/'models/cad/profile.json').read_text())
    gait=validate_gait(make_cartesian_paddle(profile))
    model=mj.MjModel.from_xml_path(str(ROOT/'models/cad/robot.xml'))
    for leg,phase_offset in (('fl',0.),('fr',.5)):
        kinematics=LegKinematics(model,leg)
        base_height=kinematics.forward((.05,0.))[2]
        recovery=[];stance=[]
        for frame in gait['trajectory']['frames']:
            q=[frame['positions'][leg+'_hip'],frame['positions'][leg+'_knee']]
            position=kinematics.forward(q);phase=(frame['phase']+phase_offset)%1
            if phase<.65:
                assert position[2]==pytest.approx(base_height,abs=1e-9)
                stance.append((phase,position[0]))
            else:recovery.append(position[2]-base_height)
        assert max(recovery)>.019 and min(recovery)>=-1e-9
        stance.sort();assert all(b[1]<a[1] for a,b in zip(stance,stance[1:]))


@pytest.mark.parametrize('stable',[False,True],ids=['generated','published-primary'])
def test_actual_cartesian_gait_release_and_udp_roundtrip(tmp_path,stable):
    import asyncio
    import threading
    from unittest.mock import patch
    from me193.sim.cartesian_paddle import make_cartesian_paddle
    from me193.robot.runtime import RobotRuntime,UDPProtocol
    from me193.controller.server import RobotClient
    from me193.updates import build_bundle,download_gaits
    profile=json.loads((ROOT/'models/cad/profile.json').read_text())
    config=json.loads((ROOT/'configs/robot-cad.json').read_text())
    gait=json.loads((ROOT/'gaits/cad/forward.json').read_text()) if stable else make_cartesian_paddle(profile)
    source=tmp_path/'input.json';source.write_text(json.dumps(gait))
    release=tmp_path/'release';build_bundle([ROOT/'gaits/demo-trot.json'],release,additional_paths=[source])
    assets={p.name:'https://github.com/a/b/releases/download/test/'+p.name for p in release.glob('*.json')}
    with patch('me193.updates.check_release',return_value={'assets':assets}),patch('me193.updates._get',side_effect=lambda u:(release/u.rsplit('/',1)[1]).read_bytes()):
        downloaded=download_gaits('a/b',tmp_path/'download',gait['model_id'])
    received=json.loads(downloaded[0].read_text());assert received==gait
    runtime=RobotRuntime(config,[],token='test',gait_dir=tmp_path/'robot')
    loop=asyncio.new_event_loop();ready=threading.Event();state={}
    def worker():
        asyncio.set_event_loop(loop)
        async def start():
            state['transport'],_=await loop.create_datagram_endpoint(lambda:UDPProtocol(runtime),local_addr=('127.0.0.1',0))
            ready.set()
        loop.run_until_complete(start());loop.run_forever();loop.close()
    thread=threading.Thread(target=worker,daemon=True);thread.start()
    try:
        assert ready.wait(3)
        client=RobotClient('127.0.0.1',state['transport'].get_extra_info('sockname')[1],'test',timeout=1)
        assert client.command('gait_upload',{'gait':received})['ok']
        assert client.command('gait_select',{'id':gait['id']})['ok']
        assert set(runtime.gaits[gait['id']]['joints'])==set(LOGICAL_SERVO_IDS)
        assert client.command('arm')['ok']
        assert client.command('manual',{'forward':1})['ok']
        assert client.command('disarm')['ok']
    finally:
        if 'transport' in state:loop.call_soon_threadsafe(state['transport'].close)
        loop.call_soon_threadsafe(loop.stop);thread.join(3);runtime.stop()


def test_published_gaits_match_certified_behavior_and_startup_pose():
    primary=json.loads((ROOT/'gaits/cad/forward.json').read_text())
    balanced=json.loads((ROOT/'gaits/cad/forward-balanced.json').read_text())
    assert primary['id']=='cad-forward-best' and balanced['id']=='cad-forward-balanced'
    for published,relative in ((primary,'artifacts/cad_cartesian_refinement/support_balanced/trial_01/gait.json'),
                               (balanced,'artifacts/cad_cartesian_refinement/support_balanced/trial_00/gait.json')):
        reference=json.loads((ROOT/relative).read_text())
        for key in ('schema_version','model_id','frequency_hz','joints','trajectory'):
            assert published[key]==reference[key]
        validate_gait(published)
    config=json.loads((ROOT/'configs/robot-cad.json').read_text())
    assert config['default_gait']==primary['id']
    assert config['home']==pytest.approx(sample_gait(primary,0))


def test_asymmetric_front_balance_preserves_fixed_rear_and_cartesian_contract():
    from me193.sim.cartesian_paddle import make_cartesian_paddle
    from me193.cad.kinematics import fk
    profile=json.loads((ROOT/'models/cad/profile.json').read_text())
    rear={'rl_hip':-.26,'rl_knee':-.68,'rr_hip':-.28,'rr_knee':-.73}
    gait=validate_gait(make_cartesian_paddle(profile,left_stroke_scale=.8,right_stroke_scale=1.2,
        left_height_offset_m=.004,right_height_offset_m=-.003,rear_pose=rear))
    fixed={**rear,'arm_l':0.,'arm_r':0.}
    for frame in gait['trajectory']['frames']:
        assert {n:frame['positions'][n] for n in fixed}==fixed
        for leg,scale,height,offset in (('fl',.8,.004,0),('fr',1.2,-.003,.5)):
            phase=(frame['phase']+offset)%1
            if phase>=.65:continue
            positions=frame['positions'];point=fk(profile,leg,positions[leg+'_hip'],positions[leg+'_knee'])
            neutral=fk(profile,leg,.05,0);u=phase/.65
            assert point[0]==pytest.approx(neutral[0]+.04*scale*(.5-u*u*(3-2*u)),abs=1e-9)
            assert point[2]==pytest.approx(neutral[2]+height,abs=1e-9)
    for command in ('forward','backward','left','right'):
        for i in range(100):
            values=sample_gait(gait,i/17,command)
            assert {n:values[n] for n in fixed}==fixed
    for kwargs in ({'left_stroke_scale':float('nan')},{'right_stroke_scale':2.},
                   {'left_height_offset_m':True},{'right_height_offset_m':.03}):
        with pytest.raises(ValueError):make_cartesian_paddle(profile,**kwargs)

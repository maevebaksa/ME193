"""Independent actual-mesh clearance and continuous lift episode accounting."""
import json
from pathlib import Path
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
LEGS=('fl','fr','rl','rr')


@pytest.fixture(scope='module')
def scene():
    mj=pytest.importorskip('mujoco')
    model=mj.MjModel.from_xml_path(str(ROOT/'models/cad_bracket/robot.xml'))
    profile=json.loads((ROOT/'models/cad_bracket/profile.json').read_text())
    return mj,model,profile


def make_tracker(scene):
    from me193.sim.clearance import FootLiftTracker
    mj,model,profile=scene;data=mj.MjData(model);mj.mj_forward(model,data)
    return FootLiftTracker(model,data,profile,1.,0.)


@pytest.mark.parametrize('tilted_ground',[False,True])
def test_compiled_mesh_clearance_matches_original_stl_world_transform(scene,tilted_ground):
    import struct
    from me193.sim.clearance import FootLiftTracker
    mj,source,profile=scene
    model=mj.MjModel.from_xml_path(str(ROOT/'models/cad_bracket/robot.xml'));data=mj.MjData(model)
    if tilted_ground:
        model.geom_quat[model.geom('ground').id]=[np.cos(.13),np.sin(.13),0,0]
        model.geom_pos[model.geom('ground').id,2]=.017
    for leg,angle in zip(LEGS,(.2,-.4,.5,-.3)):
        data.qpos[model.jnt_qposadr[model.joint(leg+'_hip').id]]=.2
        data.qpos[model.jnt_qposadr[model.joint(leg+'_knee').id]]=-.1
        data.qpos[model.jnt_qposadr[model.joint(leg+'_foot_pin').id]]=angle
    mj.mj_forward(model,data);tracker=FootLiftTracker(model,data,profile,1.,0.);actual=tracker.clearances()
    ground=model.geom('ground').id;normal=data.geom_xmat[ground].reshape(3,3)[:,2];origin=data.geom_xpos[ground]
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
    for leg in LEGS:
        raw=(ROOT/'models/cad_bracket/meshes'/(profile['legs'][leg]['foot_component']+'.stl')).read_bytes()
        count=struct.unpack_from('<I',raw,80)[0];assert len(raw)==84+50*count
        vertices=np.frombuffer(raw,dtype=dtype,offset=84)['vertices'].reshape(-1,3)
        body=data.body(leg+'_pad');world=vertices@body.xmat.reshape(3,3).T+body.xpos
        expected=np.min((world-origin)@normal)
        assert actual[leg]==pytest.approx(expected,abs=8e-8)


@pytest.mark.parametrize('height,force,samples,qualifies',[(.002,.099,20,True),(.001999,.099,20,False),
    (.002,.1,20,False),(.003,0.,19,False),(.003,0.,20,True)])
def test_clearance_force_and_continuous_duration_thresholds(scene,height,force,samples,qualifies):
    tracker=make_tracker(scene);state={leg:height for leg in LEGS};tracker.clearances=lambda:state
    for i in range(1,501):
        current=force if i<=samples else 1.
        tracker.update(i*.002,{leg:current for leg in LEGS})
    result=tracker.finish()
    assert result['all_feet_lift'] is qualifies
    assert result['complete_cycles']==1
    for leg in LEGS:
        assert result['legs'][leg]['complete_cycles_with_lift']==int(qualifies)
        if qualifies:assert result['legs'][leg]['episodes'][0]['duration_s']==pytest.approx(.04)


def test_episode_crossing_cycle_boundary_gets_one_midpoint_credit(scene):
    tracker=make_tracker(scene);tracker.clearances=lambda:{leg:.005 for leg in LEGS}
    for i in range(1,1001):
        # One forty-millisecond event crosses the one-second cycle boundary.
        force=0. if 491<=i<=510 else 1.
        tracker.update(i*.002,{leg:force for leg in LEGS})
    result=tracker.finish()
    for leg in LEGS:
        assert result['legs'][leg]['qualifying_events']==1
        assert result['legs'][leg]['credited_cycles']==[1]
        assert result['legs'][leg]['cycle_fraction']==.5
    assert not result['all_feet_lift']


def test_long_held_foot_does_not_count_as_repeated_lifting(scene):
    tracker=make_tracker(scene);tracker.clearances=lambda:{leg:.01 for leg in LEGS}
    for i in range(1,1501):tracker.update(i*.002,{leg:0. for leg in LEGS})
    result=tracker.finish();assert result['complete_cycles']==3 and not result['all_feet_lift']
    for leg in LEGS:
        assert result['legs'][leg]['maximum_airborne_duration_s']==pytest.approx(3.)
        assert result['legs'][leg]['complete_cycles_with_lift']==1


@pytest.mark.parametrize('missing',[1,2])
def test_ninety_percent_gate_is_per_leg_and_ignores_trailing_partial_cycle(scene,missing):
    tracker=make_tracker(scene);tracker.clearances=lambda:{leg:.01 for leg in LEGS}
    for i in range(1,5251):
        cycle=int((i-.5)*.002);phase=(i-.5)*.002-cycle
        forces={leg:(0. if .1<=phase<.15 and not(leg=='fl' and cycle>=10-missing) else 1.) for leg in LEGS}
        tracker.update(i*.002,forces)
    result=tracker.finish();assert result['complete_cycles']==10
    assert result['legs']['fl']['cycle_fraction']==pytest.approx((10-missing)/10)
    assert result['all_feet_lift'] is (missing==1)


@pytest.mark.parametrize('bad_time',[.002,.006])
def test_duplicate_or_missing_physics_samples_rejected(scene,bad_time):
    tracker=make_tracker(scene);tracker.clearances=lambda:{leg:.01 for leg in LEGS}
    tracker.update(.002,{leg:0 for leg in LEGS})
    with pytest.raises(ValueError,match='exactly one sample'):tracker.update(bad_time,{leg:0 for leg in LEGS})


@pytest.mark.parametrize('tilted_ground',[False,True])
def test_initial_clearance_translation_is_exact_along_plane_normal_and_only_once(scene,tmp_path,monkeypatch,tilted_ground):
    import shutil,xml.etree.ElementTree as ET
    from me193.sim import runner
    from me193.sim.clearance import FootLiftTracker
    from me193.sim.quadruped import make_quadruped_gait
    mj,_,profile=scene;folder=tmp_path/'model';shutil.copytree(ROOT/'models/cad_bracket',folder)
    if tilted_ground:
        tree=ET.parse(folder/'robot.xml');tree.find("worldbody/geom[@name='ground']").set('quat',f'{np.cos(.05)} {np.sin(.05)} 0 0');tree.write(folder/'robot.xml')
    gait=make_quadruped_gait(profile,stance_z_m=-.18)
    original=mj.mj_step;observed={};previous=[None]
    def capture(model,data):
        if previous[0] is not None:np.testing.assert_array_equal(data.qpos[:3],previous[0])
        else:
            tracker=FootLiftTracker(model,data,profile,1.,0.)
            observed['clearance']=min(tracker.clearances().values())
            observed['normal']=data.geom_xmat[model.geom('ground').id].reshape(3,3)[:,2].copy()
        original(model,data);previous[0]=data.qpos[:3].copy()
    monkeypatch.setattr(mj,'mj_step',capture)
    result=runner.run_trial(gait,folder/'robot.xml',duration=.08,settle=0,initial_sole_clearance_m=.003)
    assert observed['clearance']==pytest.approx(.003,abs=1e-10)
    assert result['initial_clearance_before_m']<.003
    np.testing.assert_allclose(result['base_initial_translation_m'],observed['normal']*(.003-result['initial_clearance_before_m']),atol=1e-10)


def test_explicit_none_initial_clearance_preserves_default_physics(scene):
    from me193.sim.quadruped import make_quadruped_gait
    from me193.sim.runner import run_trial
    _,_,profile=scene;gait=make_quadruped_gait(profile)
    default=run_trial(gait,ROOT/'models/cad_bracket/robot.xml',duration=.3,settle=.1)
    explicit=run_trial(gait,ROOT/'models/cad_bracket/robot.xml',duration=.3,settle=.1,initial_sole_clearance_m=None)
    assert default==explicit
    assert explicit['base_initial_translation_m']==[0.,0.,0.]

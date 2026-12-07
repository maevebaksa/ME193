"""Independent STEP/CAD-model and front-only paddle interoperability checks."""
import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from unittest.mock import patch

import numpy as np
import pytest

from me193.shared import sample_gait, validate_gait
from me193.sim.paddle import make_paddle_gait, sample_paddle, speed_bounds, JOINTS

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def cad():
    mj=pytest.importorskip('mujoco')
    folder=ROOT/'models/cad'
    return (mj,mj.MjModel.from_xml_path(str(folder/'robot.xml')),
            ET.parse(folder/'robot.urdf').getroot(),json.loads((folder/'profile.json').read_text()),
            json.loads((folder/'manifest.json').read_text()))


def stl_vertices(path):
    import struct
    raw=path.read_bytes();count=struct.unpack_from('<I',raw,80)[0]
    assert len(raw)==84+50*count
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
    return np.frombuffer(raw,dtype=dtype,offset=84)['vertices'].reshape(-1,3)


def test_cad_all_meshes_reconstruct_complete_step_assembly(cad):
    _,model,urdf,profile,manifest=cad
    components=[c for c in manifest['components'] if c['included_robot']]
    assert len(components)==85 and len(manifest['excluded_objects'])==1
    visuals=urdf.findall('link/visual')
    assert len(visuals)==85
    assert {v.get('name') for v in visuals}=={c['id'] for c in components}
    rotation=np.array(profile['cad_to_robot_rotation'])
    assert np.linalg.det(rotation)==pytest.approx(1)
    for component in components:
        origin=np.array(manifest['links'][component['owner_link']]['origin_robot_m'])
        local=stl_vertices(ROOT/'models/cad'/component['link_mesh'])
        original=stl_vertices(ROOT/'artifacts/cad_inspection'/component['mesh'])
        np.testing.assert_allclose(local+origin,original@rotation.T,atol=8e-8)
    assert model.nmesh==85


def test_cad_mass_inertias_and_purchased_assemblies_counted_once(cad):
    _,model,urdf,profile,manifest=cad
    components={c['id']:c for c in manifest['components']}
    included=[c for c in components.values() if c['included_robot']]
    assert sum(c['mass_kg'] for c in included)==pytest.approx(profile['total_mass_kg'])
    assert model.body_mass.sum()==pytest.approx(profile['total_mass_kg'])
    assert sum(c['mass_kg'] for c in included if c.get('mass_category')=='battery')==pytest.approx(.362873896)
    pi=[c for c in included if 'raspberry' in c.get('mass_category','').lower()]
    assert pi and sum(c['mass_kg'] for c in pi)==pytest.approx(.046)
    groups=manifest['servo_component_groups']
    assert len(groups)==10 and len({c for group in groups for c in group})==30
    for group in groups:assert sum(components[c]['mass_kg'] for c in group)==pytest.approx(.054)
    for link in urdf.findall('link'):
        inertial=link.find('inertial');v=inertial.find('inertia').attrib
        tensor=np.array([[float(v['ixx']),float(v['ixy']),float(v['ixz'])],
                         [float(v['ixy']),float(v['iyy']),float(v['iyz'])],
                         [float(v['ixz']),float(v['iyz']),float(v['izz'])]])
        values=np.linalg.eigvalsh(tensor)
        assert np.all(values>0) and values[2]<=values[:2].sum()+1e-12
        np.testing.assert_allclose(tensor,manifest['links'][link.get('name')]['inertia_com_kg_m2'],atol=1e-12)
        assert float(inertial.find('mass').get('value'))==pytest.approx(model.body(link.get('name')).mass[0])
        parts=[c for c in included if c['owner_link']==link.get('name')]
        mass=sum(c['mass_kg'] for c in parts)
        center=sum(c['mass_kg']*np.array(c['com_robot_m']) for c in parts)/mass
        accumulated=np.zeros((3,3))
        for part in parts:
            delta=np.array(part['com_robot_m'])-center
            accumulated+=np.array(part['inertia_com_kg_m2'])+part['mass_kg']*(np.dot(delta,delta)*np.eye(3)-np.outer(delta,delta))
        np.testing.assert_allclose(tensor,accumulated,atol=1e-12)


@pytest.mark.parametrize('angles',[(0.,0.),(.2,-.25),(-.3,.3)])
def test_cad_urdf_joint_frames_match_mujoco_and_ik(cad,angles):
    mj,model,urdf,profile,_=cad
    from me193.sim.kinematics import LegKinematics
    from me193.cad.kinematics import fk as analytical_fk,ik as analytical_ik
    data=mj.MjData(model)
    poses={'base':np.eye(4)};poses['base'][:3,3]=model.body('base').pos
    for joint in urdf.findall('joint'):
        name=joint.get('name');q=angles[0] if name.endswith('hip') else angles[1]
        jid=model.joint(name).id;data.qpos[model.jnt_qposadr[jid]]=q
        axis=np.fromstring(joint.find('axis').get('xyz'),sep=' ')
        cross=np.array([[0,-axis[2],axis[1]],[axis[2],0,-axis[0]],[-axis[1],axis[0],0]])
        transform=np.eye(4);transform[:3,:3]=np.eye(3)+math.sin(q)*cross+(1-math.cos(q))*(cross@cross)
        origin=joint.find('origin');assert origin.get('rpy','0 0 0')=='0 0 0'
        transform[:3,3]=np.fromstring(origin.get('xyz'),sep=' ')
        poses[joint.find('child').get('link')]=poses[joint.find('parent').get('link')]@transform
    mj.mj_forward(model,data)
    for name,pose in poses.items():
        np.testing.assert_allclose(data.body(name).xpos,pose[:3,3],atol=1e-10)
        np.testing.assert_allclose(data.body(name).xmat.reshape(3,3),pose[:3,:3],atol=1e-10)
    for leg in ('fl','fr','rl','rr'):
        fk=LegKinematics(model,leg);target=fk.forward(angles)
        expected=poses[leg+'_lower']@np.r_[profile['legs'][leg]['toe_vector_m'],1.]
        np.testing.assert_allclose(target,expected[:3],atol=1e-9)
        local_target=analytical_fk(profile,leg,*angles)
        np.testing.assert_allclose(local_target+model.body('base').pos,target,atol=1e-9)
        analytical_solution=analytical_ik(profile,leg,local_target,reference=angles)
        np.testing.assert_allclose(analytical_fk(profile,leg,*analytical_solution),local_target,atol=1e-9)
        solution=fk.inverse(target,initial=(.05,-.05))
        np.testing.assert_allclose(fk.forward(solution),target,atol=1e-5)
        with pytest.raises(ValueError):fk.inverse(target,initial=(9.,9.))
        with pytest.raises(ValueError):fk.inverse(target+[0,.1,0])


def test_cad_neutral_collision_and_real_pad_friction(cad):
    mj,model,_,profile,_=cad
    data=mj.MjData(model);mj.mj_forward(model,data)
    assert data.ncon==0
    for leg,geom_name in profile['foot_geoms'].items():
        geom=model.geom(geom_name).id
        assert model.geom_priority[geom]>model.geom_priority[model.geom('ground').id]
        coefficient=.8 if leg.startswith('f') else .1
        model.geom_friction[geom,0]=coefficient
        mj.mj_resetData(model,data);mj.mj_forward(model,data)
        mesh=model.geom_dataid[geom];start=model.mesh_vertadr[mesh];count=model.mesh_vertnum[mesh]
        vertices=model.mesh_vert[start:start+count]@data.geom_xmat[geom].reshape(3,3).T+data.geom_xpos[geom]
        data.qpos[2]-=vertices[:,2].min()+.001
        mj.mj_forward(model,data)
        contacts=[c for c in data.contact if geom in (c.geom1,c.geom2)]
        assert contacts
        for contact in contacts:assert contact.friction[0]==pytest.approx(coefficient)


def test_cad_trial_has_asset_provenance_and_model_isolation(cad):
    from me193.sim.runner import run_trial
    _,_,_,profile,_=cad
    gait=make_paddle_gait(profile)
    result=run_trial(gait,ROOT/'models/cad/robot.xml',duration=.3,settle=.1)
    assert len(result['asset_sha256'])==85 and result['control']=='front_paddle'
    assert result['paddle_slew_rad_s']==1 and not result['hardware_validated']
    assert math.isfinite(result['speed_m_s']) and result['absolute_mechanical_work_J']>=0
    assert result['speed_cm_s']==pytest.approx(100*result['speed_m_s'])
    gait['model_id']='wrong-model'
    with pytest.raises(ValueError,match='model_id'):run_trial(gait,ROOT/'models/cad/robot.xml',duration=.3,settle=.1)


def paddle_profile():
    """Explicit synthetic wide limits exercise signs, independent of unknown hardware."""
    return {'model_id':'paddle-test','joints':{name:{'neutral_rad':.1 if name.endswith('knee') else 0.,
        'direction':-1 if name.startswith(('fr','rr')) else 1,
        'min_rad':-1.5,'max_rad':1.5} for name in JOINTS}}


@pytest.mark.parametrize('mode',['alternating','synchronized'])
def test_front_only_paddle_keeps_rear_and_arm_exactly_fixed(mode):
    rear={'rl_hip':.2,'rl_knee':.3,'rr_hip':-.2,'rr_knee':-.3}
    arm={'arm_l':.4,'arm_r':-.4}
    gait=make_paddle_gait(paddle_profile(),mode=mode,rear_pose=rear,arm_pose=arm)
    fixed={**rear,**arm}
    for command in ('forward','backward','left','right'):
        fronts=[]
        for t in np.linspace(0,3/gait['frequency_hz'],301):
            values=sample_gait(gait,float(t),command)
            assert {name:values[name] for name in fixed}==fixed
            assert all(-1.5<=v<=1.5 for v in values.values())
            fronts.append([values[name] for name in ('fl_hip','fl_knee','fr_hip','fr_knee')])
        assert np.all(np.ptp(fronts,axis=0)>.1)


def test_paddle_cycle_boundaries_are_continuous_with_bounded_target_speed():
    gait=make_paddle_gait(paddle_profile())
    frequency=gait['frequency_hz'];duty=gait['paddle']['duty_factor'];eps=1e-7
    bounds=speed_bounds(gait)
    for entry in gait['paddle']['legs'].values():
        for boundary in (0,duty,1):
            t=(boundary-entry['phase_cycles'])/frequency
            before=sample_paddle(gait,t-eps);after=sample_paddle(gait,t+eps)
            for name in (entry['hip'],entry['knee']):
                assert abs(after[name]-before[name])<1e-6
    for t in np.linspace(0,1/frequency,500):
        before=sample_paddle(gait,float(t)-eps);after=sample_paddle(gait,float(t)+eps)
        for name in JOINTS:
            assert abs(after[name]-before[name])/(2*eps)<=bounds[name]+1e-5


def test_paddle_fixed_joint_tampering_and_overtravel_rejected():
    gait=make_paddle_gait(paddle_profile())
    bad=copy.deepcopy(gait);bad['joints']['rl_hip']['amplitude_rad']=.1
    with pytest.raises(ValueError):validate_gait(bad)
    tight=paddle_profile();tight['joints']['fl_knee']['max_rad']=.2
    with pytest.raises(ValueError):make_paddle_gait(tight)


def test_runtime_paddle_entry_is_slew_bounded_and_rear_settles_to_support():
    from me193.robot.runtime import RobotRuntime
    profile=paddle_profile();rear={name:.25 for name in ('rl_hip','rl_knee','rr_hip','rr_knee')}
    gait=make_paddle_gait(profile,rear_pose=rear)
    config={'model_id':profile['model_id'],'arm_joints':['arm_l','arm_r'],'gait_slew_rad_s':1.,
        'joints':{name:dict(spec,id=i+1,zero_deg=100) for i,(name,spec) in enumerate(profile['joints'].items())}}
    now=[0.];runtime=RobotRuntime(config,[gait],clock=lambda:now[0])
    runtime.dispatch('arm',{});runtime.dispatch('manual',{'forward':1})
    previous=dict(runtime.hardware.positions)
    for _ in range(30):
        now[0]+=.02;runtime.last_seen=now[0];runtime.tick()
        current=dict(runtime.hardware.positions)
        assert all(abs(current[n]-previous[n])<=.02000001 for n in JOINTS)
        previous=current
    for name,value in rear.items():assert current[name]==pytest.approx(value)
    for _ in range(50):
        now[0]+=.02;runtime.last_seen=now[0];runtime.tick()
        for name,value in rear.items():assert runtime.hardware.positions[name]==pytest.approx(value)
    assert runtime.hardware.positions['arm_l']==0 and runtime.hardware.positions['arm_r']==0


def test_release_keeps_provisional_and_cad_bundles_separate(tmp_path):
    from me193.updates import build_bundle,download_gaits
    old_path=ROOT/'gaits/demo-trot.json';old=json.loads(old_path.read_text())
    profile=paddle_profile();profile['model_id']='cad-test-v1'
    new=make_paddle_gait(profile);new_path=tmp_path/'cad-gait.json'
    new_path.write_text(json.dumps(new));release=tmp_path/'release'
    build_bundle([old_path],release,additional_paths=[new_path])
    assets={p.name:'https://github.com/a/b/releases/download/v-test/'+p.name for p in release.glob('*.json')}
    with patch('me193.updates.check_release',return_value={'assets':assets}),patch('me193.updates._get',side_effect=lambda u:(release/u.rsplit('/',1)[1]).read_bytes()):
        old_files=download_gaits('a/b',tmp_path/'old-client',old['model_id'])
        cad_files=download_gaits('a/b',tmp_path/'cad-client',new['model_id'])
        assert json.loads(old_files[0].read_text())==old
        assert json.loads(cad_files[0].read_text())==new
        with pytest.raises(ValueError,match='model'):download_gaits('a/b',tmp_path/'wrong-client','unknown-model')

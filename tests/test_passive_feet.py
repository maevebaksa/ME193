"""Independent mechanical correction checks: four free foot pins, ten servos."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from me193.shared import LOGICAL_SERVO_IDS

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture
def passive():
    mj=pytest.importorskip('mujoco');folder=ROOT/'models/cad_passive'
    return mj,mj.MjModel.from_xml_path(str(folder/'robot.xml')),json.loads((folder/'profile.json').read_text()),json.loads((folder/'manifest.json').read_text())


def test_four_unactuated_hinges_have_no_position_hold_or_friction_lock(passive):
    mj,model,profile,_=passive
    assert model.njnt==15 and model.nu==10 and model.nv==20 and model.nq==21
    assert {model.actuator(i).name for i in range(model.nu)}==set(LOGICAL_SERVO_IDS)
    actuated=set(model.actuator_trnid[:,0])
    urdf=ET.parse(ROOT/'models/cad_passive/robot.urdf').getroot()
    assert len(urdf.findall('joint'))==14
    for name in profile['passive_joints']:
        joint=model.joint(name).id;dof=model.jnt_dofadr[joint]
        assert joint not in actuated and model.jnt_type[joint]==mj.mjtJoint.mjJNT_HINGE
        assert not model.jnt_limited[joint] and model.jnt_stiffness[joint]==0
        assert model.dof_frictionloss[dof]==0 and model.dof_armature[dof]==0
        assert model.dof_damping[dof]==pytest.approx(.001)
        assert urdf.find(f"joint[@name='{name}']").get('type')=='continuous'


def test_foot_mass_inertia_and_mesh_ownership_moved_without_duplication(passive):
    mj,model,profile,manifest=passive
    data=mj.MjData(model);mj.mj_forward(model,data)
    old=json.loads((ROOT/'models/cad/manifest.json').read_text())
    assert model.body_mass.sum()==pytest.approx(old['total_mass_kg'])
    assert profile['total_mass_kg']==pytest.approx(old['total_mass_kg'])
    assigned=[component for link in manifest['links'].values() for component in link['components']]
    assert len(assigned)==len(set(assigned))==85
    components={c['id']:c for c in manifest['components']}
    rotation=np.array(profile['cad_to_robot_rotation'])
    for name,spec in profile['passive_joints'].items():
        leg=name[:2];part=components[spec['source_component']];pad=manifest['links'][leg+'_pad']
        assert pad['components']==[part['id']] and part['owner_link']==leg+'_pad'
        assert part['id'] not in manifest['links'][leg+'_lower']['components']
        assert model.body(leg+'_pad').mass[0]==pytest.approx(part['mass_kg'])
        np.testing.assert_allclose(pad['inertia_com_kg_m2'],part['inertia_com_kg_m2'],atol=1e-12)
        bore=next(c for c in part['cylinders'] if abs(c['radius_mm']-4)<1e-6)
        axis=rotation@bore['axis'];origin=rotation@np.array(bore['origin_mm'])*.001
        anchor=np.array(spec['origin_robot_m'])
        assert np.linalg.norm(np.cross(anchor-origin,axis))<1e-9
        assert abs(np.dot(axis,model.jnt_axis[model.joint(name).id]))==pytest.approx(1)
        np.testing.assert_allclose(data.xanchor[model.joint(name).id],anchor+model.body('base').pos,atol=1e-10)


def test_passive_rotation_changes_sole_not_controlled_pin_and_has_free_response(passive):
    mj,model,_,_=passive
    model.opt.gravity[:]=0
    data=mj.MjData(model);data.qpos[2]=2.;mj.mj_forward(model,data)
    for leg in ('fl','fr','rl','rr'):
        jid=model.joint(leg+'_foot_pin').id;qi=model.jnt_qposadr[jid];di=model.jnt_dofadr[jid]
        pin=data.site(leg+'_toe').xpos.copy();centroid=data.site(leg+'_foot_centroid').xpos.copy()
        data.qpos[qi]=.5;mj.mj_forward(model,data)
        np.testing.assert_allclose(data.site(leg+'_toe').xpos,pin,atol=1e-12)
        assert np.linalg.norm(data.site(leg+'_foot_centroid').xpos-centroid)>.004
        assert data.qfrc_actuator[di]==0 and data.qfrc_passive[di]==0
    starts={leg:float(data.qpos[model.jnt_qposadr[model.joint(leg+'_foot_pin').id]]) for leg in ('fl','fr','rl','rr')}
    for leg in starts:data.qfrc_applied[model.jnt_dofadr[model.joint(leg+'_foot_pin').id]]=.001
    for _ in range(50):mj.mj_step(model,data)
    for leg,value in starts.items():
        jid=model.joint(leg+'_foot_pin').id
        assert abs(data.qpos[model.jnt_qposadr[jid]]-value)>.01
        assert data.qfrc_actuator[model.jnt_dofadr[jid]]==0


def test_passive_foot_ground_contact_rotates_without_actuator(passive):
    mj,model,_,_=passive;data=mj.MjData(model)
    for leg in ('fl','fr','rl','rr'):data.qpos[model.jnt_qposadr[model.joint(leg+'_foot_pin').id]]=.3
    contact_seen=set();angles={leg:[] for leg in ('fl','fr','rl','rr')}
    for _ in range(750):
        mj.mj_step(model,data);mj.mj_forward(model,data)
        for contact in data.contact:
            for leg in angles:
                if model.geom(leg+'_foot').id in (contact.geom1,contact.geom2):contact_seen.add(leg)
        for leg in angles:
            jid=model.joint(leg+'_foot_pin').id;angles[leg].append(data.qpos[model.jnt_qposadr[jid]])
            assert data.qfrc_actuator[model.jnt_dofadr[jid]]==0
    assert contact_seen==set(angles)
    assert all(np.ptp(values)>.05 for values in angles.values())


def test_passive_trial_indexes_only_ten_servos_and_rejects_old_model(passive):
    from me193.sim.quadruped import make_quadruped_gait
    from me193.sim.runner import run_trial
    _,_,profile,_=passive;gait=make_quadruped_gait(profile)
    metrics=run_trial(gait,ROOT/'models/cad_passive/robot.xml',duration=.5,settle=.1)
    assert set(metrics['joint_limit_margins_rad'])==set(LOGICAL_SERVO_IDS)
    assert metrics['model_id']=='me193-cad-passive-v2'
    old=json.loads((ROOT/'gaits/cad/forward.json').read_text())
    with pytest.raises(ValueError,match='model_id'):run_trial(old,ROOT/'models/cad_passive/robot.xml',duration=.5,settle=.1)


def test_passive_qzero_preserves_every_cad_visual_world_placement(passive):
    mj,model,_,manifest=passive
    old=mj.MjModel.from_xml_path(str(ROOT/'models/cad/robot.xml'))
    data=mj.MjData(model);olddata=mj.MjData(old);mj.mj_forward(model,data);mj.mj_forward(old,olddata)
    assert model.nmesh==old.nmesh==85
    for component in manifest['components']:
        if not component['included_robot']:continue
        name=component['id']+'_visual'
        bounds=[]
        for m,d in ((model,data),(old,olddata)):
            geom=m.geom(name).id;mesh=m.geom_dataid[geom];start=m.mesh_vertadr[mesh];count=m.mesh_vertnum[mesh]
            vertices=m.mesh_vert[start:start+count]@d.geom_xmat[geom].reshape(3,3).T+d.geom_xpos[geom]
            bounds.append(np.r_[vertices.min(axis=0),vertices.max(axis=0)])
        np.testing.assert_allclose(*bounds,atol=1e-7)

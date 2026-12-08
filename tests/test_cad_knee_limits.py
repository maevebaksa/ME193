"""The v4 model changes knee constraints, not robot geometry or motor capability."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def models():
    mj=pytest.importorskip('mujoco');folders=[ROOT/'models'/n for n in ('cad_bracket','cad_clearance')]
    return mj,folders,[mj.MjModel.from_xml_path(str(p/'robot.xml')) for p in folders]


def test_v4_compiled_urdf_profile_and_control_limits_match_independent_cad_bounds(models):
    _,folders,(_,model)=models;folder=folders[1]
    profile=json.loads((folder/'profile.json').read_text());urdf=ET.parse(folder/'robot.urdf').getroot()
    scan=json.loads((ROOT/'artifacts/cad_validation/knee_clearance/knee_clearance.json').read_text())
    assert profile['model_id']=='me193-cad-clearance-v4' and len(scan['legs'])==4
    for leg,record in scan['legs'].items():
        name=leg+'_knee';joint=model.joint(name).id;actuator=model.actuator(name).id
        bounds={b['sign']:b for b in record['bounds']};expected=[bounds[-1]['clear_rad'],bounds[1]['clear_rad']]
        spec=profile['joints'][name];limit=urdf.find(f"joint[@name='{name}']/limit")
        assert record['neutral_overlap_mm3']<=record['threshold_mm3']==.01
        assert spec['min_rad']==expected[0] and spec['max_rad']==expected[1]
        np.testing.assert_allclose(model.jnt_range[joint],expected,atol=1e-10)
        np.testing.assert_allclose(model.actuator_ctrlrange[actuator],expected,atol=1e-10)
        np.testing.assert_allclose([float(limit.get('lower')),float(limit.get('upper'))],expected,atol=1e-10)
        assert model.jnt_limited[joint] and model.actuator_ctrllimited[actuator]
        for bound in bounds.values():
            assert bound['clear_overlap_mm3']<=.01
            if bound['blocked_rad'] is not None:assert bound['blocked_overlap_mm3']>.01


def test_v4_preserves_mass_component_ownership_geometry_and_actuator_physics(models):
    _,folders,(old,new)=models
    manifests=[json.loads((p/'manifest.json').read_text()) for p in folders]
    assert manifests[0]['components']==manifests[1]['components']
    assert manifests[0]['links']==manifests[1]['links']
    for attribute in ('body_mass','body_inertia','body_ipos','body_iquat','body_pos','body_quat',
                      'actuator_gainprm','actuator_biasprm','actuator_forcerange','actuator_trnid',
                      'geom_pos','geom_quat','geom_friction','geom_contype','geom_conaffinity'):
        np.testing.assert_array_equal(getattr(old,attribute),getattr(new,attribute))
    assert new.body_mass.sum()==pytest.approx(2.7189312543621615)
    meshes=list((folders[1]/'meshes').glob('*.stl'));assert len(meshes)==85
    for path in meshes:assert path.read_bytes()==(folders[0]/'meshes'/path.name).read_bytes()


def test_v4_keeps_four_unactuated_passive_feet_and_ten_servos(models):
    mj,folders,(old,new)=models
    assert new.nu==10 and new.njnt==15 and new.nq==21 and new.nv==20
    profiles=[json.loads((p/'profile.json').read_text()) for p in folders]
    assert profiles[0]['passive_joints']==profiles[1]['passive_joints']
    assert profiles[0]['actuator']==profiles[1]['actuator']
    data=mj.MjData(new);data.qpos[2]=2.;mj.mj_forward(new,data)
    for leg in ('fl','fr','rl','rr'):
        joint=new.joint(leg+'_foot_pin').id;dof=new.jnt_dofadr[joint]
        assert joint not in new.actuator_trnid[:,0]
        np.testing.assert_array_equal(new.jnt_range[joint],old.jnt_range[old.joint(leg+'_foot_pin').id])
        assert new.jnt_stiffness[joint]==0 and new.dof_frictionloss[dof]==0
        assert new.dof_damping[dof]==.001 and data.qfrc_actuator[dof]==0


def test_v4_archived_cad_source_and_output_hashes_match(models):
    _,folders,_=models;folder=folders[1];record=json.loads((folder/'provenance.json').read_text())
    digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    for name,expected in record['outputs'].items():assert digest(folder/name)==expected
    for source in record['sources']:assert digest(folder/source['archive'])==source['sha256']
    assert digest(ROOT/record['original_step']['path'])==record['original_step']['sha256']

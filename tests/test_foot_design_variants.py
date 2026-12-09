import copy
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'.sim-deps'))
import mujoco
from scripts.foot_design_variants import apply_variant,validate_variant,transformed_inertia,VARIANTS


def setup_model():
    path=ROOT/'models/cad_mass_v5/robot.xml';tree=ET.parse(path).getroot()
    compiler=tree.find('compiler');directory=compiler.get('meshdir','')
    for mesh in tree.findall('asset/mesh'):
        mesh.set('file',str((path.parent/directory/mesh.get('file')).resolve()))
    compiler.attrib.pop('meshdir',None)
    profile=json.loads(path.with_name('profile.json').read_text())
    gait=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    reference={n:s['offset_rad'] for n,s in gait['joints'].items()}
    return tree,profile,reference


def test_identity_does_not_mutate_xml():
    tree,profile,ref=setup_model();before=ET.tostring(tree)
    assert apply_variant(tree,profile,{},ref)['identity']
    assert ET.tostring(tree)==before


@pytest.mark.parametrize('v',[{'scale':[0,1,1]},{'scale':[1,float('nan'),1]},
    {'hinge_offsets_deg':[10,-10]},{'hinge_offsets_deg':[0,0]},
    {'mass_mode':'invented'},{'world_tilt_clamp':15}])
def test_invalid_variant_rejected(v):
    with pytest.raises(ValueError):validate_variant(v)


def test_inertia_transformation_matches_uniform_scaling():
    original=np.diag([2.,3.,4.])
    assert transformed_inertia(original,[2,2,2],1)==pytest.approx(original*4)
    assert transformed_inertia(original,[2,2,2],8)==pytest.approx(original*32)
    transformed=transformed_inertia(original,[.8,1.3,.9],.8*1.3*.9)
    assert np.linalg.eigvalsh(transformed).min()>0
    # Inverse affine operation recovers the original tensor.
    assert transformed_inertia(transformed,[1/.8,1/1.3,1/.9],1/(.8*1.3*.9))==pytest.approx(original)


def foot_extent(model):
    data=mujoco.MjData(model);mujoco.mj_forward(model,data)
    gid=model.geom('fl_foot').id;bid=model.body('fl_pad').id;mesh=int(model.geom_dataid[gid])
    start=int(model.mesh_vertadr[mesh]);count=int(model.mesh_vertnum[mesh])
    vertices=model.mesh_vert[start:start+count]
    world=vertices@data.geom_xmat[gid].reshape(3,3).T+data.geom_xpos[gid]
    local=(world-data.xpos[bid])@data.xmat[bid].reshape(3,3)
    return np.ptp(local,axis=0)


@pytest.mark.parametrize('mass_mode',['constant_density','constant_mass'])
def test_compiled_geometry_and_mass_change_consistently(mass_mode):
    tree,profile,ref=setup_model();original=mujoco.MjModel.from_xml_string(ET.tostring(tree,encoding='unicode'))
    old=copy.deepcopy(tree);scale=np.array([.8,1.3,1.1])
    result=apply_variant(tree,profile,dict(id='scaled',scale=scale.tolist(),mass_mode=mass_mode),ref)
    model=mujoco.MjModel.from_xml_string(ET.tostring(tree,encoding='unicode'))
    assert foot_extent(model)==pytest.approx(foot_extent(original)*scale,rel=1e-5,abs=1e-8)
    ratio=float(np.prod(scale)) if mass_mode=='constant_density' else 1.
    for leg in ('fl','fr','rl','rr'):
        assert model.body(leg+'_pad').mass[0]==pytest.approx(original.body(leg+'_pad').mass[0]*ratio)
        assert model.joint(leg+'_foot_pin').range==pytest.approx(original.joint(leg+'_foot_pin').range)
        assert np.all(model.body(leg+'_pad').inertia>0)
        assert result['feet'][leg]['mass_after_kg']==pytest.approx(model.body(leg+'_pad').mass[0])
    assert ET.tostring(tree.find('.//body[@name="base"]/inertial'))==ET.tostring(old.find('.//body[@name="base"]/inertial'))
    assert model.nu==original.nu # no foot actuator added


def test_stops_are_fixed_relative_limits_with_original_axes_and_mass():
    tree,profile,ref=setup_model();original=copy.deepcopy(tree)
    result=apply_variant(tree,profile,VARIANTS['stop_25'],ref)
    for leg in ('fl','fr','rl','rr'):
        j=tree.find(f'.//joint[@name="{leg}_foot_pin"]');before=original.find(f'.//joint[@name="{leg}_foot_pin"]')
        assert j.get('axis')==before.get('axis')
        assert j.get('stiffness')=='0'
        limits=np.array(list(map(float,j.get('range').split())))
        old=np.array(list(map(float,before.get('range').split())))
        assert limits[0]>=old[0] and limits[1]<=old[1]
        assert limits[1]-limits[0]<=np.deg2rad(50)+1e-12
        assert limits==pytest.approx(result['feet'][leg]['hinge_after_rad'])
        assert ET.tostring(tree.find(f'.//body[@name="{leg}_pad"]/inertial'))==ET.tostring(original.find(f'.//body[@name="{leg}_pad"]/inertial'))
    mujoco.MjModel.from_xml_string(ET.tostring(tree,encoding='unicode'))

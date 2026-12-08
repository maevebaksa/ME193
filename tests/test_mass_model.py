"""Independent v5 component accounting and compiled inertial agreement."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
V4=ROOT/'models/cad_clearance';V5=ROOT/'models/cad_mass_v5'

def read(path):return json.loads(path.read_text(encoding='utf-8'))

def test_mass_components_purchased_parts_and_ten_servo_assemblies():
    old=read(V4/'manifest.json');new=read(V5/'manifest.json')
    assert len(new['components'])==len(old['components'])
    assert [c['id'] for c in new['components']]==[c['id'] for c in old['components']]
    assert sum(c.get('mass_category')=='pla' for c in new['components'])==22
    for before,after in zip(old['components'],new['components']):
        if before.get('mass_category')!='pla':assert after==before
        assert after['owner_link']==before['owner_link']
    parts={c['id']:c for c in new['components']}
    assert parts['part_072']['mass_kg']==pytest.approx(.35)
    groups=new['servo_component_groups'];assert groups==old['servo_component_groups'] and len(groups)==10
    assert len(set(n for group in groups for n in group))==30
    masses=[sum(parts[n]['mass_kg'] for n in group) for group in groups]
    assert all(m==pytest.approx(.054) for m in masses)
    assigned=[n for link in new['links'].values() for n in link['components']]
    assert len(assigned)==len(set(assigned))==85
    assert sum(parts[n]['mass_kg'] for n in assigned)==pytest.approx(new['total_mass_kg'])
    assert new['total_mass_kg']==pytest.approx(2.534465424,abs=1e-9)

def test_v5_geometry_constraints_and_actuators_unchanged():
    def canonical(path):
        root=ET.parse(path).getroot();root.attrib.pop('model',None);root.attrib.pop('name',None)
        def walk(node):return (node.tag,tuple(sorted(node.attrib.items())),tuple(walk(c) for c in node if c.tag!='inertial'))
        return walk(root)
    for name in ('robot.xml','robot.urdf'):assert canonical(V4/name)==canonical(V5/name)
    old={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (V4/'meshes').iterdir()}
    new={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (V5/'meshes').iterdir()}
    assert old==new and len(new)==85

def test_link_mass_com_tensor_independent_component_sum_and_urdf_mjcf_agree():
    mujoco=pytest.importorskip('mujoco');model=mujoco.MjModel.from_xml_path(str(V5/'robot.xml'))
    manifest=read(V5/'manifest.json');parts={c['id']:c for c in manifest['components']}
    urdf=ET.parse(V5/'robot.urdf')
    assert model.nu==10 and model.njnt==15
    for name,link in manifest['links'].items():
        components=[parts[n] for n in link['components']];mass=sum(c['mass_kg'] for c in components)
        com=sum(c['mass_kg']*np.array(c['com_robot_m']) for c in components)/mass
        tensor=np.zeros((3,3))
        for c in components:
            delta=np.array(c['com_robot_m'])-com
            tensor+=np.array(c['inertia_com_kg_m2'])+c['mass_kg']*(np.eye(3)*np.dot(delta,delta)-np.outer(delta,delta))
        bid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name)
        rotation=np.zeros(9);mujoco.mju_quat2Mat(rotation,model.body_iquat[bid]);rotation=rotation.reshape(3,3)
        compiled=rotation@np.diag(model.body_inertia[bid])@rotation.T
        assert model.body_mass[bid]==pytest.approx(mass)
        np.testing.assert_allclose(model.body_ipos[bid],com-link['origin_robot_m'],atol=1e-13)
        np.testing.assert_allclose(compiled,tensor,rtol=1e-10,atol=1e-14)
        u=urdf.find(f".//link[@name='{name}']/inertial")
        assert float(u.find('mass').get('value'))==pytest.approx(mass)
        np.testing.assert_allclose(np.fromstring(u.find('origin').get('xyz'),sep=' '),model.body_ipos[bid],atol=1e-13)
        assert np.allclose(np.fromstring(u.find('origin').get('rpy','0 0 0'),sep=' '),0)
        i=u.find('inertia');ut=np.array([[float(i.get('ixx')),float(i.get('ixy')),float(i.get('ixz'))],[float(i.get('ixy')),float(i.get('iyy')),float(i.get('iyz'))],[float(i.get('ixz')),float(i.get('iyz')),float(i.get('izz'))]])
        np.testing.assert_allclose(ut,tensor,rtol=1e-12,atol=1e-14)
        eig=np.linalg.eigvalsh(tensor);assert eig[0]>0 and eig[0]+eig[1]>=eig[2]-1e-12

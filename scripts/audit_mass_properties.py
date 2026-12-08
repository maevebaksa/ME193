"""Read-only mass/COM/inertia audit; prints JSON without rebuilding model files."""
import hashlib
import json
from collections import Counter,defaultdict
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

ROOT=Path(__file__).resolve().parents[1]


def main():
    paths=[ROOT/p for p in ('artifacts/cad_inspection/assembly.json','configs/component_masses.json','models/cad_clearance/manifest.json','models/cad_clearance/profile.json','models/cad_clearance/robot.xml','models/cad_clearance/robot.urdf')]
    before={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    original,config,manifest,profile=[json.loads(p.read_text()) for p in paths[:4]]
    components=manifest['components'];included=[c for c in components if c['included_robot']]
    assert len(components)==86 and len(included)==85
    assert [c['id'] for c in components if not c['included_robot']]==['part_085']
    assert len({c['id'] for c in components})==len(components)
    by_id={c['id']:c for c in components};R=np.array(manifest['cad_to_robot_rotation'])
    np.testing.assert_allclose(R@R.T,np.eye(3));assert np.linalg.det(R)==1
    for old,c in zip(original['components'],components):
        for key in ('id','volume_mm3','surface_mm2','com_mm','unit_density_inertia_mm5'):assert old[key]==c[key]
        if not c['included_robot']:continue
        assert c['volume_mm3']>0 and c['mass_kg']>0
        np.testing.assert_allclose(c['com_robot_m'],R@np.array(c['com_mm'])*.001,rtol=0,atol=1e-14)
        expected=R@np.array(c['unit_density_inertia_mm5'])@R.T*c['mass_kg']/c['volume_mm3']*1e-6
        np.testing.assert_allclose(c['inertia_com_kg_m2'],expected,rtol=1e-12,atol=1e-14)
        eigen=np.linalg.eigvalsh(expected);assert eigen.min()>0 and eigen[-1]<=eigen[:2].sum()+1e-12
    ownership=Counter(x for link in manifest['links'].values() for x in link['components'])
    assert set(ownership)=={c['id'] for c in included} and set(ownership.values())=={1}
    groups=manifest['servo_component_groups'];assert len(groups)==10
    assert len(set(x for group in groups for x in group))==30
    for group in groups:assert abs(sum(by_id[x]['mass_kg'] for x in group)-config['components']['lx16a']['mass_kg'])<1e-14
    total=sum(c['mass_kg'] for c in included);com=sum(c['mass_kg']*np.array(c['com_robot_m']) for c in included)/total
    model=mujoco.MjModel.from_xml_path(str(paths[4]));data=mujoco.MjData(model);mujoco.mj_forward(model,data)
    urdf=ET.parse(paths[5]).getroot();maximum_error=0.;compiled_error=0.
    for name,link in manifest['links'].items():
        parts=[by_id[x] for x in link['components']];mass=sum(c['mass_kg'] for c in parts)
        center=sum(c['mass_kg']*np.array(c['com_robot_m']) for c in parts)/mass
        inertia=np.zeros((3,3))
        for c in parts:
            delta=np.array(c['com_robot_m'])-center
            inertia+=np.array(c['inertia_com_kg_m2'])+c['mass_kg']*(np.dot(delta,delta)*np.eye(3)-np.outer(delta,delta))
        maximum_error=max(maximum_error,float(np.max(np.abs(inertia-np.array(link['inertia_com_kg_m2'])))))
        np.testing.assert_allclose(center-np.array(link['origin_robot_m']),link['com_local_m'],atol=1e-14)
        bid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name);matrix=np.empty(9);mujoco.mju_quat2Mat(matrix,model.body_iquat[bid]);matrix=matrix.reshape(3,3)
        compiled=matrix@np.diag(model.body_inertia[bid])@matrix.T
        compiled_error=max(compiled_error,float(np.max(np.abs(compiled-inertia))))
        np.testing.assert_allclose(compiled,inertia,rtol=1e-8,atol=1e-12)
        assert abs(model.body_mass[bid]-mass)<1e-12
        uj=urdf.find(f"link[@name='{name}']/inertial")
        assert abs(float(uj.find('mass').get('value'))-mass)<1e-12
        tensor=uj.find('inertia');expect={'ixx':inertia[0,0],'iyy':inertia[1,1],'izz':inertia[2,2],'ixy':inertia[0,1],'ixz':inertia[0,2],'iyz':inertia[1,2]}
        assert all(abs(float(tensor.get(k))-v)<1e-12 for k,v in expect.items())
    np.testing.assert_allclose(data.subtree_com[1]-np.array([0,0,profile['spawn_height_m']]),com,atol=1e-11)
    categories=defaultdict(float)
    for c in included:categories[c['mass_category']]+=c['mass_kg']
    for key in ('raspberry_pi_4_model_b','adafruit_lsm6dsox_lis3mdl_4517','battery'):
        assert abs(categories[key]-config['components'][key]['mass_kg'])<1e-12
    pla=[c for c in included if c['mass_category']=='pla']
    solid_mass=sum(c['volume_mm3']*1.24e-6 for c in pla)
    clipped=[c['id'] for c in pla if c['print_estimate']['shell_volume_mm3']>=c['volume_mm3']-1e-9]
    for p in paths:assert hashlib.sha256(p.read_bytes()).hexdigest()==before[str(p.relative_to(ROOT))]
    print(json.dumps(dict(passed=True,source_hashes=before,robot_components=85,excluded_components=1,links=len(manifest['links']),servos=10,
        total_mass_kg=total,category_mass_kg=dict(categories),cad_zero_pose_com_robot_m=com.tolist(),
        max_recomputed_link_inertia_error_kg_m2=maximum_error,max_compiled_tensor_error_kg_m2=compiled_error,
        pla_part_count=len(pla),pla_solid_mass_kg=solid_mass,pla_effective_material_fraction=categories['pla']/solid_mass,
        pla_shell_clipped_to_whole_part=clipped,model_files_unchanged=True),indent=2))


if __name__=='__main__':main()

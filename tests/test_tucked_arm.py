"""Independent articulated CAD mass/geometry checks for the tucked gripper arm."""
import json
from pathlib import Path

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('angle',[0.,-.3,-.6])
def test_arm_cad_global_axis_transform_matches_compiled_model(angle):
    mj=pytest.importorskip('mujoco')
    folder=ROOT/'models/cad_bracket'
    manifest=json.loads((folder/'manifest.json').read_text())
    model=mj.MjModel.from_xml_path(str(folder/'robot.xml'));data=mj.MjData(model)
    for name in ('arm_l','arm_r'):
        joint=model.joint(name).id
        assert model.jnt_range[joint,0]<angle<model.jnt_range[joint,1]
        data.qpos[model.jnt_qposadr[joint]]=angle
    mj.mj_forward(model,data)
    # CAD interference uses rotations about original global anchors. Check
    # that composing these transforms reproduces MuJoCo's local hierarchy.
    transforms={'base':np.eye(4)}
    for name in ('arm_upper','arm_lower'):
        link=manifest['links'][name];anchor=np.array(link['origin_robot_m'])
        c,s=np.cos(angle),np.sin(angle)
        rotation=np.array([[c,0,s],[0,1,0],[-s,0,c]])
        local=np.eye(4);local[:3,:3]=rotation;local[:3,3]=anchor-rotation@anchor
        transforms[name]=transforms[link['parent']]@local
        body=data.body(name)
        parts=[p for p in manifest['components'] if p['owner_link']==name]
        mass=sum(p['mass_kg'] for p in parts)
        centers=[(transforms[name]@np.r_[p['com_robot_m'],1])[:3] for p in parts]
        center=sum(p['mass_kg']*v for p,v in zip(parts,centers))/mass
        np.testing.assert_allclose(center+data.body('base').xpos,body.xipos,atol=1e-10)
        np.testing.assert_allclose(transforms[name][:3,:3],body.xmat.reshape(3,3),atol=1e-10)
        assert mass==pytest.approx(model.body(name).mass[0])
    assert model.body_mass.sum()==pytest.approx(2.7189312543621615)
    assert model.nu==10

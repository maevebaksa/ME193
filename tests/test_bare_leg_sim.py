import json
from pathlib import Path
import numpy as np
import pytest
from scripts.bare_leg_sim import build_model,run_trial,LEGS,ROOT,mujoco


def test_removal_changes_only_pad_bodies_and_exact_mass_and_dofs():
    hinged,_,hi=build_model('hinged');bare,_,bi=build_model('bare')
    expected=sum(hinged.body_mass[hinged.body(l+'_pad').id] for l in LEGS)
    assert hi['model_mass_kg']-bi['model_mass_kg']==pytest.approx(expected,abs=1e-12)
    assert bi['removed_foot_mass_kg']==pytest.approx(expected)
    assert hinged.nq-bare.nq==4 and hinged.nv-bare.nv==4
    for leg in LEGS:
        assert mujoco.mj_name2id(bare,mujoco.mjtObj.mjOBJ_BODY,leg+'_pad')==-1
        assert mujoco.mj_name2id(bare,mujoco.mjtObj.mjOBJ_JOINT,leg+'_foot_pin')==-1
        assert mujoco.mj_name2id(bare,mujoco.mjtObj.mjOBJ_GEOM,leg+'_foot')==-1
        h=hinged.geom(leg+'_shank_contact').id;b=bare.geom(leg+'_shank_contact').id
        assert bare.geom_contype[b] and bare.geom_conaffinity[b]
        assert bare.geom_type[b]==mujoco.mjtGeom.mjGEOM_MESH
        assert np.allclose(hinged.geom_size[h],bare.geom_size[b])
        assert hinged.body_mass[hinged.body(leg+'_lower').id]==bare.body_mass[bare.body(leg+'_lower').id]


def test_invalid_foot_mode_rejected():
    with pytest.raises(ValueError):build_model('rounded_cap')


def test_bare_smoke_grounding_and_measured_time_are_real(tmp_path):
    gait=json.loads((ROOT/'gaits/forward120/supported-crawl.json').read_text())
    m=run_trial(gait,foot_mode='bare',duration=.3,settle=.1,record_dir=tmp_path)
    assert m['initial_state']['collision_floor_m']==pytest.approx(.002,abs=1e-8)
    assert m['complete_cycles']==pytest.approx(m['measured_duration_s']*.25*gait['frequency_hz'])
    assert all(t<=m['measured_duration_s']+1e-8 for t in m['contact_time_s'].values())
    assert m['unintended_ground_contact_time_s']<=m['measured_duration_s']+1e-8
    assert (tmp_path/'trace.csv').is_file()

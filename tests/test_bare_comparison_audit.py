"""Independent invariants for the matched CAD foot-removal study."""
import math
import sys
from pathlib import Path

import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'.sim-deps'))
np=pytest.importorskip('numpy')
mujoco=pytest.importorskip('mujoco')
from scripts.bare_leg_sim import build_model, LEGS


def test_only_pad_subtrees_and_their_mass_are_removed():
    hinged,_,hi=build_model('hinged')
    bare,_,bi=build_model('bare')
    original=mujoco.MjModel.from_xml_path(str(ROOT/'models/cad_mass_v5/robot.xml'))
    expected=sum(original.body_mass[original.body(leg+'_pad').id] for leg in LEGS)
    assert expected==pytest.approx(.0627464056946835,abs=1e-12)
    assert hi['model_mass_kg']==pytest.approx(float(original.body_mass.sum()))
    assert hi['model_mass_kg']-bi['model_mass_kg']==pytest.approx(expected,abs=1e-12)
    assert bi['removed_foot_mass_kg']==pytest.approx(expected)
    assert hinged.njnt-bare.njnt==4 and hinged.nbody-bare.nbody==4
    assert hinged.nu==bare.nu==10
    for leg in LEGS:
        for kind,name in [('body',leg+'_pad'),('joint',leg+'_foot_pin'),('geom',leg+'_foot')]:
            assert mujoco.mj_name2id(bare,getattr(mujoco.mjtObj,'mjOBJ_'+kind.upper()),name)==-1
        for suffix in ('_upper','_lower'):
            before=hinged.body(leg+suffix).id;after=bare.body(leg+suffix).id
            assert np.allclose(hinged.body_mass[before],bare.body_mass[after])
            assert np.allclose(hinged.body_ipos[before],bare.body_ipos[after])
            assert np.allclose(hinged.body_inertia[before],bare.body_inertia[after])


def test_both_models_have_identical_active_shank_collision_and_motor_envelope():
    hinged,hp,_=build_model('hinged',.0005)
    bare,bp,_=build_model('bare',.0005)
    for leg in LEGS:
        a=hinged.geom(leg+'_shank_contact').id;b=bare.geom(leg+'_shank_contact').id
        assert hinged.geom_contype[a] and bare.geom_contype[b]
        assert hinged.geom_conaffinity[a] and bare.geom_conaffinity[b]
        assert np.allclose(hinged.geom_pos[a],bare.geom_pos[b])
        assert np.allclose(hinged.geom_quat[a],bare.geom_quat[b])
        assert np.allclose(hinged.geom_friction[a],bare.geom_friction[b])
        assert hinged.mesh(hinged.geom_dataid[a]).name==bare.mesh(bare.geom_dataid[b]).name
    assert hp['actuator']==bp['actuator']
    assert hp['actuator']['torque_limit_nm']==pytest.approx(1.4709975)
    assert hp['actuator']['speed_limit_rad_s']==pytest.approx(5.8177642)
    for field in ('actuator_gainprm','actuator_biasprm','actuator_forcerange'):
        assert np.allclose(getattr(hinged,field),getattr(bare,field))


def test_negative_roll_means_left_side_down():
    angle=math.radians(-6.)
    rotation=np.array([[1,0,0],[0,math.cos(angle),-math.sin(angle)],[0,math.sin(angle),math.cos(angle)]])
    # Robot-left is positive Y. Its world height is negative after negative roll.
    assert (rotation@np.array([0,1,0]))[2]<0
    assert math.degrees(math.atan2(rotation[2,1],rotation[2,2]))==pytest.approx(-6.)


def test_torque_peak_between_trace_samples_is_not_lost(tmp_path,monkeypatch):
    import csv
    import json
    from scripts.bare_leg_sim import run_trial
    gait=json.loads((ROOT/'gaits/forward120/supported-crawl.json').read_text())
    original=mujoco.mj_step2
    injected=[]
    def spike(model,data):
        original(model,data)
        # Inject a one-step observer input between the 60ms and 80ms logs.
        # This does not alter qpos/qvel or the next physics-step force state.
        if .0695<float(data.time)<.0705:
            data.actuator_velocity[model.actuator('fl_hip').id]=5.8177642*.999999
            injected.append(float(data.time))
    monkeypatch.setattr(mujoco,'mj_step2',spike)
    result=run_trial(gait,foot_mode='bare',duration=.12,settle=.01,record_dir=tmp_path)
    rows=list(csv.DictReader((tmp_path/'trace.csv').open()))
    assert len(injected)==1
    traced_peak=max(float(r['torque_utilization']) for r in rows if float(r['time_s'])>=.01)
    assert result['torque_utilization_peak']>10*traced_peak

"""CAD-derived passive bracket stops and sole-down initialization checks."""
import json
import math
from pathlib import Path
import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]


@pytest.fixture
def bracket():
    mj=pytest.importorskip('mujoco');folder=ROOT/'models/cad_bracket'
    return mj,mj.MjModel.from_xml_path(str(folder/'robot.xml')),json.loads((folder/'profile.json').read_text())


def test_passive_limits_match_exact_cad_clear_side_interference_bounds(bracket):
    _,model,profile=bracket
    scan=json.loads((ROOT/'artifacts/cad_foot_clearance/clearance_scan.json').read_text())
    assert model.nu==10 and model.njnt==15
    assert profile['model_id']=='me193-cad-bracket-v3' and profile['passive_foot_initialization']=='sole_down'
    for leg in ('fl','fr','rl','rr'):
        jid=model.joint(leg+'_foot_pin').id;dof=model.jnt_dofadr[jid]
        expected=[math.radians(b['clear_deg']) for b in scan[leg]['bounds']]
        assert model.jnt_limited[jid]
        np.testing.assert_allclose(model.jnt_range[jid],expected,atol=1e-10)
        assert jid not in model.actuator_trnid[:,0]
        assert model.jnt_stiffness[jid]==0 and model.dof_frictionloss[dof]==0
        assert scan[leg]['neutral_overlap_mm3']==0


def test_bracket_stop_force_only_at_interference_boundary_not_a_position_servo(bracket):
    mj,model,_=bracket;model.opt.gravity[:]=0;data=mj.MjData(model);data.qpos[2]=2.
    for leg in ('fl','fr','rl','rr'):
        jid=model.joint(leg+'_foot_pin').id;qi=model.jnt_qposadr[jid];di=model.jnt_dofadr[jid]
        for value,expected_sign in ((0.,0),(model.jnt_range[jid,0]-.1,1),(model.jnt_range[jid,1]+.1,-1)):
            data.qpos[qi]=value;mj.mj_forward(model,data)
            assert data.qfrc_actuator[di]==0 and data.qfrc_passive[di]==0
            if expected_sign:assert data.qfrc_constraint[di]*expected_sign>0
            else:assert data.qfrc_constraint[di]==pytest.approx(0,abs=1e-12)
        data.qpos[qi]=0


def test_bracket_runner_starts_soles_down_and_records_initial_validity(bracket):
    from me193.sim.quadruped import make_quadruped_gait
    from me193.sim.runner import run_trial
    _,model,profile=bracket
    gait=make_quadruped_gait(profile)
    result=run_trial(gait,ROOT/'models/cad_bracket/robot.xml',duration=.5,settle=.4,
                     pad_friction={leg+'_foot':[.8,.005,.0001] for leg in ('fl','fr','rl','rr')})
    assert result['passive_foot_initialization']=='sole_down'
    for leg in ('fl','fr','rl','rr'):
        stats=result['foot_orientation'][leg]
        assert stats['initial_sole_tilt_deg']<1e-5 and not stats['initial_inverted']
        assert stats['maximum_actuator_torque_Nm']==0
    old=json.loads((ROOT/'models/cad_passive/profile.json').read_text())
    assert model.body_mass.sum()==pytest.approx(old['total_mass_kg'])


@pytest.mark.parametrize('platform',[False,True],ids=['ground','world-platform'])
def test_per_foot_contact_accounting_matches_independent_contact_callbacks(bracket,tmp_path,monkeypatch,platform):
    import csv,shutil,xml.etree.ElementTree as ET
    from me193.sim.quadruped import make_quadruped_gait
    from me193.sim import runner
    mj,_,profile=bracket;modelpath=ROOT/'models/cad_bracket/robot.xml'
    if platform:
        folder=tmp_path/'model';shutil.copytree(modelpath.parent,folder);modelpath=folder/'robot.xml'
        tree=ET.parse(modelpath)
        ET.SubElement(tree.find('worldbody'),'geom',name='audit_platform',type='box',pos='0 0 .005',size='.5 .3 .005')
        tree.write(modelpath)
    observed={};platform_contacts=[];original=mj.mj_contactForce
    def capture(model,data,index,output):
        original(model,data,index,output)
        key=round(float(data.time),9);entry=observed.setdefault(key,dict(indices=set(),forces={leg:0. for leg in ('fl','fr','rl','rr')},total=0.))
        assert index not in entry['indices'],'same contact force counted twice in one physics step'
        entry['indices'].add(index);contact=data.contact[index]
        assert model.geom_bodyid[contact.geom1]==0 or model.geom_bodyid[contact.geom2]==0
        normal=max(0.,float(output[0]));entry['total']+=normal
        for geom in (contact.geom1,contact.geom2):
            bodyname=model.body(model.geom_bodyid[geom]).name
            if bodyname in ('fl_pad','fr_pad','rl_pad','rr_pad'):entry['forces'][bodyname[:2]]+=normal
            if model.geom(geom).name=='audit_platform':platform_contacts.append(normal)
    monkeypatch.setattr(mj,'mj_contactForce',capture);monkeypatch.setattr(runner,'plot_trial',lambda *args:None)
    result=runner.run_trial(make_quadruped_gait(profile),modelpath,duration=.8,settle=.2,record_dir=tmp_path/'trial')
    rows=list(csv.DictReader((tmp_path/'trial/foot_contact.csv').open()))
    assert rows and observed
    expected_steps=round(result['measured_interval_s']/.002)+1
    for leg,stats in result['foot_contact'].items():
        assert stats['motion_steps']==expected_steps
        assert stats['loaded_motion_steps']+stats['unloaded_motion_steps']==expected_steps
        assert stats['peak_normal_force_N']==pytest.approx(max(entry['forces'][leg] for entry in observed.values()))
        expected_loaded=sum(entry['forces'][leg]>=.1 for entry in observed.values())
        assert stats['loaded_motion_steps']==expected_loaded
    assert result['peak_ground_contact_force_N']==pytest.approx(max(entry['total'] for entry in observed.values()))
    for row in rows:
        key=round(float(row['time_s']),9);entry=observed.get(key,dict(forces={leg:0. for leg in ('fl','fr','rl','rr')},total=0.))
        for leg in entry['forces']:
            assert float(row[leg+'_normal_force_N'])==pytest.approx(entry['forces'][leg])
        assert sum(entry['forces'].values())<=entry['total']+1e-9
    if platform:assert max(platform_contacts)>0

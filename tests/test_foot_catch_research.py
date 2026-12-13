"""Independent checks for the isolated passive-foot research experiment."""
import copy
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'.sim-deps'))
import mujoco
from scripts.foot_catch_sim import to_cad,contact_mu,rebuild_contact_constraints,run_trial
from scripts.optimize_foot_catch import assessment,make_gait,BASE
from me193.cad.kinematics import fk
from me193.leg_coordinates import planar_fk,outward_sign,MODEL_ID


def test_hardware_to_cad_preserves_all_four_pin_positions_and_knee_branch():
    profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
    gait=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    for frame in gait['trajectory']['frames']:
        q=frame['positions'];cad=to_cad(profile,q)
        for leg,item in profile['legs'].items():
            upper=item['knee_vector_m'];lower=item['toe_vector_m']
            x,down=planar_fk(q[leg+'_hip'],q[leg+'_knee'],math.hypot(upper[0],upper[2]),math.hypot(lower[0],lower[2]))
            expected=np.asarray(item['hip_origin_m'])+np.array([outward_sign(leg)*x,upper[1]+lower[1],-down])
            assert fk(profile,leg,cad[leg+'_hip'],cad[leg+'_knee'])==pytest.approx(expected,abs=1e-12)
            assert q[leg+'_knee']>0


def test_localized_pad_friction_distinguishes_bottom_edge_and_trim():
    args=dict(sole_z=-.0185,half_length=.03,mu_high=1.2,mu_low=.25,trim_m=.004)
    assert contact_mu([0,0,-.0185],'trimmed',**args)==1.2
    assert contact_mu([.029,0,-.0185],'sole',**args)==1.2
    assert contact_mu([.029,0,-.0185],'trimmed',**args)==.25
    assert contact_mu([-.029,0,-.0185],'trimmed',**args)==.25
    assert contact_mu([0,0,0],'sole',**args)==.25
    assert contact_mu([0,0,0],'full',**args)==1.2


def test_changed_contact_friction_affects_actual_constraint_force():
    xml='<mujoco><option timestep=".002" cone="pyramidal"/><worldbody><geom type="plane" size="1 1 .1"/><body pos="0 0 .049"><freejoint/><geom type="sphere" size=".05" mass="1" friction="1 .005 .0001"/></body></worldbody></mujoco>'
    forces=[]
    for mu in (.01,2.):
        model=mujoco.MjModel.from_xml_string(xml);data=mujoco.MjData(model);data.qvel[0]=1.
        mujoco.mj_step1(model,data)
        assert data.ncon>0
        for contact in data.contact:contact.friction[:2]=mu
        rebuild_contact_constraints(model,data);mujoco.mj_step2(model,data)
        forces.append(abs(float(data.qfrc_constraint[0])))
    assert forces[1]>10*forces[0]


def test_research_candidate_keeps_convention_and_limits_peak_target_rate():
    gait=make_gait(dict(BASE))
    assert gait['model_id']==MODEL_ID
    assert gait['metadata']['hardware_validated'] is False
    assert gait['metadata']['max_target_joint_rate_rad_s']<=2.50000001
    original=json.loads((ROOT/'gaits/forward120/passive-foot-crawl.json').read_text())
    # UDP publication rounds angles before calculating the cyclic speed cap.
    frames = original['trajectory']['frames']
    for a,b in zip(gait['trajectory']['frames'],frames,strict=True):
        assert a['phase']==b['phase']
        assert {n:round(q,5) for n,q in a['positions'].items()}==b['positions']
    peak = max(abs(frames[(i+1)%len(frames)]['positions'][n]-q)*len(frames)
               for i,f in enumerate(frames) for n,q in f['positions'].items())
    assert original['frequency_hz']==pytest.approx(min(.5,2.5/peak),abs=1e-12)
    assert gait['frequency_hz']==pytest.approx(BASE['frequency'],abs=1e-12)


def test_feasible_candidate_always_beats_failed_candidate_and_tipping_is_rejected():
    good=dict(fallen=False,body_tilt_peak_deg=5.,loaded_tilt_peak_deg=10.,tracking_peak_deg=2.,
              torque_utilization_peak=.5,speed_m_s=.001,drift_m=.001,
              loaded_tilt_time_s={'30':0.,'60':0.,'80':0.},duration_s=30.)
    bad=dict(good,loaded_tilt_peak_deg=70.,speed_m_s=.1,loaded_tilt_time_s={'30':2.,'60':1.,'80':0.})
    accepted=assessment([good,good]);rejected=assessment([good,bad])
    assert accepted['qualified'] and not rejected['qualified']
    assert accepted['score']>rejected['score']


def test_short_dynamic_trial_has_no_passive_foot_actuation_and_preserves_gait():
    gait=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text());original=copy.deepcopy(gait)
    result=run_trial(gait,duration=.6,settle=.2)
    assert gait==original
    assert result['model_mass_kg']==pytest.approx(2.5344654242249725)
    assert all(foot['max_passive_actuator_torque_Nm']==0 for foot in result['feet'].values())
    assert result['reference_mode']=='previous_reference'
    assert 'NOT reproduction' in result['caveat']
    profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
    assert profile['servo_bus_voltage_v']==profile['actuator']['reference_voltage_v']==6
    assert profile['actuator']['torque_limit_nm']==pytest.approx(1.4709975)


def test_old_cad_limit_conflict_is_rejected_not_silently_clamped():
    gait=json.loads((ROOT/'gaits/forward120/passive-foot-crawl.json').read_text())
    with pytest.raises(ValueError,match='CAD joint limit violated: rl_knee'):
        run_trial(gait,duration=.6,settle=.2)

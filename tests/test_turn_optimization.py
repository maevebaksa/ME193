"""Independent checks of research-only signed-sweep turning and yaw scoring."""
import copy
import json
import math
from pathlib import Path

import numpy as np
import pytest

from me193.cad.kinematics import fk
from me193.shared import sample_gait
from scripts.optimize_turning import BASE, assess, make_turn


@pytest.fixture(scope='module')
def profile():
    return json.loads((Path(__file__).resolve().parents[1]/'models/cad_clearance/profile.json').read_text())


@pytest.mark.parametrize('direction,inside',[('left',{'fl','rl'}),('right',{'fr','rr'})])
@pytest.mark.parametrize('ratio',[-1.,0.,.5])
def test_signed_sweep_preserves_lift_timing_and_other_legs(profile,direction,inside,ratio):
    params=dict(BASE,inner_ratio=ratio)
    gait=make_turn(profile,params,direction)
    reference=make_turn(profile,dict(BASE,inner_ratio=1.),direction)
    phases=reference['metadata']['leg_phase_cycles']
    for frame,original in zip(gait['trajectory']['frames'],reference['trajectory']['frames']):
        assert frame['phase']==original['phase']
        phase=frame['phase']
        weights={leg:math.exp(4*(math.cos(2*math.pi*(phase-((1+BASE['duty_factor'])/2-phases[leg])+.04))-1)) for leg in phases}
        shift=BASE['weight_shift_x_m']*sum(w*(1 if leg.startswith('r') else -1) for leg,w in weights.items())/sum(weights.values())
        for leg in phases:
            q=frame['positions'];q0=original['positions']
            observed=fk(profile,leg,q[leg+'_hip'],q[leg+'_knee'])
            initial=fk(profile,leg,q0[leg+'_hip'],q0[leg+'_knee'])
            # A reversed longitudinal sweep must not reverse recovery timing.
            np.testing.assert_allclose(observed[1:],initial[1:],atol=2e-9)
            center=(.17 if leg.startswith('f') else -.2)-shift
            expected=center+ratio*(initial[0]-center) if leg in inside else initial[0]
            assert observed[0]==pytest.approx(expected,abs=2e-9)
            if leg not in inside:
                assert q[leg+'_hip']==q0[leg+'_hip']
                assert q[leg+'_knee']==q0[leg+'_knee']
        assert frame['positions']['arm_l']==frame['positions']['arm_r']==0.
        for name,value in frame['positions'].items():
            assert profile['joints'][name]['min_rad']+.03<=value<=profile['joints'][name]['max_rad']-.03
    assert gait['metadata']['research_only'] is True
    assert gait['metadata']['allow_turning'] is False
    for phase in np.linspace(0,1,81):
        assert sample_gait(gait,float(phase/gait['frequency_hz']))==sample_gait(gait,float(phase/gait['frequency_hz']),command='forward')


def metrics(**updates):
    value=dict(unwrapped_heading_change_deg=450.,final_heading_change_deg=90.,
        measured_interval_s=10.,forward_displacement_m=3.,lateral_displacement_m=4.,
        fallen=False,feet_never_inverted=True,minimum_joint_limit_margin_rad=.02,
        maximum_body_tilt_deg=15.,foot_lift={'all_feet_lift':True,'complete_cycles':3})
    value.update(updates)
    return value


def test_scoring_uses_unwrapped_yaw_and_net_drift_not_wrapped_endpoint():
    result=assess(metrics(),'left')
    assert result['valid']
    assert result['requested_yaw_rate_deg_s']==45.
    assert result['net_translation_rate_m_s']==.5
    assert result['score']==40.
    other=assess(metrics(unwrapped_heading_change_deg=-450.,final_heading_change_deg=-90.),'right')
    assert other['score']==result['score']


@pytest.mark.parametrize('update,gate',[
    ({'fallen':True},'no_fall'),({'feet_never_inverted':False},'feet_upright'),
    ({'minimum_joint_limit_margin_rad':.01999},'joint_clearance'),
    ({'maximum_body_tilt_deg':15.001},'body_tilt'),
    ({'foot_lift':{'all_feet_lift':False,'complete_cycles':3}},'foot_lift'),
    ({'foot_lift':{'all_feet_lift':True,'complete_cycles':2}},'enough_cycles'),
    ({'unwrapped_heading_change_deg':3.},'correct_direction'),
    ({'unwrapped_heading_change_deg':-450.},'correct_direction')])
def test_failed_guard_cannot_enter_turn_leaderboard(update,gate):
    result=assess(metrics(**update),'left')
    assert not result['valid'] and not result['gates'][gate]
    assert result['score']<=-1001.


def test_geometry_generation_rejects_unreachable_parameters(profile):
    with pytest.raises(ValueError):
        make_turn(profile,dict(BASE,stance_z_m=-.5),'left')


def test_generator_does_not_mutate_parameters_or_profile(profile):
    saved=copy.deepcopy(profile);params=copy.deepcopy(BASE)
    make_turn(profile,params,'left')
    assert params==BASE and profile==saved

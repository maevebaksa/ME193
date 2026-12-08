import json
from pathlib import Path
import numpy as np
import pytest
from me193.cad.kinematics import fk
from me193.sim.turning_v2 import make_turn

PROFILE=json.loads((Path(__file__).resolve().parents[1]/'models/cad_mass_v5/profile.json').read_text())

@pytest.mark.parametrize('direction',['left','right'])
def test_signed_inside_stroke_does_not_reverse_recovery_clock(direction):
    p=dict(stroke_m=.035,lift_m=.025,front_x_m=.14,rear_x_m=-.14,stance_z_m=-.215,
        weight_shift_x_m=0.,weight_shift_roll_rad=0.,arm_angle=-.2)
    positive=make_turn(PROFILE,dict(p,inner_ratio=.2),direction)
    negative=make_turn(PROFILE,dict(p,inner_ratio=-.8),direction)
    inside=('fl','rl') if direction=='left' else ('fr','rr')
    for a,b in zip(positive['trajectory']['frames'],negative['trajectory']['frames']):
        assert a['phase']==b['phase']
        for leg in ('fl','fr','rl','rr'):
            pa=fk(PROFILE,leg,a['positions'][leg+'_hip'],a['positions'][leg+'_knee'])
            pb=fk(PROFILE,leg,b['positions'][leg+'_hip'],b['positions'][leg+'_knee'])
            np.testing.assert_allclose(pa[1:],pb[1:],atol=1e-10)
            center=.14 if leg.startswith('f') else -.14
            assert pb[0]-center==pytest.approx((pa[0]-center)*(-4 if leg in inside else 1),abs=1e-10)
        assert b['positions']['arm_l']==b['positions']['arm_r']==-.2
        assert not any('pin' in name for name in b['positions'])

def test_half_cycle_origin_shifts_phase_without_changing_trajectory_geometry():
    p=dict(stroke_m=.03,lift_m=.025,front_x_m=.14,rear_x_m=-.14,stance_z_m=-.215)
    original=make_turn(PROFILE,p,'right')
    shifted=make_turn(PROFILE,dict(p,phase_origin_cycles=.5),'right')
    for i,frame in enumerate(shifted['trajectory']['frames']):
        expected=original['trajectory']['frames'][(i+48)%96]['positions']
        assert frame['positions']==pytest.approx(expected,abs=1e-10)

@pytest.mark.parametrize('parameters',[{'unknown':1},{'inner_ratio':True},{'lift_m':float('nan')},{'frequency_hz':0},{'rear_phase_cycles':1.1}])
def test_malformed_turn_options_rejected(parameters):
    with pytest.raises(ValueError):make_turn(PROFILE,parameters,'left')

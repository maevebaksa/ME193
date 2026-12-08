import json
from pathlib import Path
import numpy as np
import pytest
from me193.sim.turning_reserve import make_turn,DEFAULTS
from me193.cad.kinematics import fk
ROOT=Path(__file__).resolve().parents[1]

def inputs():
 profile=json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
 record=json.loads((ROOT/'artifacts/cad_motor_reserve_v1/forward/formal_v2/hillclimb_19502/proposal_0009.json').read_text())
 p=dict(DEFAULTS);p.update({k:v for k,v in record['parameters'].items() if k in p})
 p.update(inner_ratio=1.,inner_rear_scale=1.,rear_phase_cycles=(.5+record['parameters']['rear_phase_cycles'])%1,phase_origin_cycles=0.,inside_height_offset_m=0.)
 return profile,p,record['gait']

@pytest.mark.parametrize('direction',['left','right'])
def test_unity_inside_stroke_preserves_forward_targets_to_machine_precision(direction):
 profile,p,forward=inputs();gait=make_turn(profile,p,direction)
 actual=gait['trajectory']['frames'];expected=forward['trajectory']['frames']
 assert len(actual)==len(expected)==96
 for a,b in zip(actual,expected):
  assert a['phase']==b['phase']
  assert set(a['positions'])==set(b['positions'])
  assert a['positions']==pytest.approx(b['positions'],rel=0,abs=1e-12)

@pytest.mark.parametrize('direction',['left','right'])
@pytest.mark.parametrize('ratio',[0.,-.5])
def test_signed_inside_stroke_keeps_height_clock_outside_legs_and_arms(direction,ratio):
 profile,p,_=inputs();base=make_turn(profile,p,direction)
 p['inner_ratio']=ratio;changed=make_turn(profile,p,direction)
 inside={'fl','rl'} if direction=='left' else {'fr','rr'}
 assert set(changed['joints'])=={'fl_hip','fl_knee','fr_hip','fr_knee','rl_hip','rl_knee','rr_hip','rr_knee','arm_l','arm_r'}
 for a,b in zip(base['trajectory']['frames'],changed['trajectory']['frames']):
  assert a['phase']==b['phase']
  for name in ('arm_l','arm_r'):assert a['positions'][name]==b['positions'][name]==p['arm_angle']
  for leg in ('fl','fr','rl','rr'):
   av=fk(profile,leg,a['positions'][leg+'_hip'],a['positions'][leg+'_knee'])
   bv=fk(profile,leg,b['positions'][leg+'_hip'],b['positions'][leg+'_knee'])
   assert av[1:]==pytest.approx(bv[1:],abs=1e-10)
   if leg not in inside:assert av==pytest.approx(bv,abs=1e-10)
   for joint in ('hip','knee'):
    name=leg+'_'+joint;spec=profile['joints'][name]
    assert spec['min_rad']+.04<=b['positions'][name]<=spec['max_rad']-.04
 # Recovery occurs at the same sampled phases even when signed sweep reverses.
 for leg in inside:
  az=[fk(profile,leg,f['positions'][leg+'_hip'],f['positions'][leg+'_knee'])[2] for f in base['trajectory']['frames']]
  bz=[fk(profile,leg,f['positions'][leg+'_hip'],f['positions'][leg+'_knee'])[2] for f in changed['trajectory']['frames']]
  assert az==pytest.approx(bz,abs=1e-10)

@pytest.mark.parametrize('changes',[{'inner_ratio':float('nan')},{'inner_ratio':True},{'inner_ratio':-3},{'unknown':0},{'stance_profile':'bad'}])
def test_bad_turn_parameters_rejected(changes):
 profile,p,_=inputs();p.update(changes)
 with pytest.raises(ValueError):make_turn(profile,p,'left')

def test_actual_cad_joint_margin_enforced():
 profile,p,_=inputs();profile['joints']['fl_hip']['max_rad']=.1
 with pytest.raises(ValueError):make_turn(profile,p,'left')


@pytest.mark.parametrize('direction',['left','right'])
def test_negative_ratio_reverses_only_sweep_about_moving_weight_shift_center(direction):
 profile,p,_=inputs()
 trajectories={}
 for ratio in (1.,0.,-.5):
  p['inner_ratio']=ratio;trajectories[ratio]=make_turn(profile,p,direction)['trajectory']['frames']
 legs=('fl','rl') if direction=='left' else ('fr','rr')
 for i in range(96):
  for leg in legs:
   x={}
   for ratio,frames in trajectories.items():
    q=frames[i]['positions'];x[ratio]=fk(profile,leg,q[leg+'_hip'],q[leg+'_knee'])[0]
   assert x[-.5]-x[0.]==pytest.approx(-.5*(x[1.]-x[0.]),abs=1e-10)

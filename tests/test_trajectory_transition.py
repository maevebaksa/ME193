import math
import pytest
from me193.leg_coordinates import MODEL_ID,planar_fk,planar_ik
from me193.robot.trajectory_transition import slew_foot_targets


@pytest.fixture
def config():
    joints={}
    for leg in ('fl','fr','rl','rr'):
        for part in ('hip','knee'):
            joints[leg+'_'+part]={'zero_deg':120.,'direction':1,'min_rad':-2.,'max_rad':2.}
    joints['arm_l']={'zero_deg':120.,'direction':-1,'min_rad':-1.,'max_rad':1.}
    return {'model_id':MODEL_ID,'joints':joints}


@pytest.mark.parametrize('leg',['fl','fr','rl','rr'])
def test_steps_follow_foot_segment_and_joint_rate(config,leg):
    names=(leg+'_hip',leg+'_knee')
    start=planar_ik(.08,.21);end=planar_ik(-.04,.21)
    current=dict(zip(names,start));desired=dict(zip(names,end));desired['arm_l']=.3
    for _ in range(500):
        before=planar_fk(*(current[n] for n in names))
        after=slew_foot_targets(config,current,desired,.02,.8)
        foot=planar_fk(*(after[n] for n in names))
        assert abs(foot[1]-.21)<1e-10
        assert -.04-1e-10<=foot[0]<=.08+1e-10
        assert all(abs(after[n]-current[n])<=.016+1e-10 for n in names)
        assert after['arm_l']==.3
        current=after
        if max(abs(current[n]-desired[n]) for n in names)<1e-8:break
    else:pytest.fail('Transition never reached target')


def test_lifting_transition_never_targets_deeper_than_either_endpoint(config):
    start=planar_ik(.09,.22);end=planar_ik(-.02,.18)
    names=('fl_hip','fl_knee');current=dict(zip(names,start));desired=dict(zip(names,end))
    for _ in range(500):
        before=planar_fk(*(current[n] for n in names))
        current=slew_foot_targets(config,current,desired,.02,1.)
        foot=planar_fk(*(current[n] for n in names))
        assert .18-1e-10<=foot[1]<=before[1]+1e-10
        if max(abs(current[n]-desired[n]) for n in names)<1e-8:break
    else:pytest.fail('Transition never reached target')


def test_negative_current_knee_requires_stand(config):
    with pytest.raises(ValueError,match='Stand'):
        slew_foot_targets(config,{'fl_hip':.5,'fl_knee':-.2},{'fl_hip':.5,'fl_knee':.2},.02,1.)


@pytest.mark.parametrize('dt,rate',[(-1,1),(float('nan'),1),(.02,0),(.02,-1),(.02,float('inf'))])
def test_invalid_timing_rejected(config,dt,rate):
    with pytest.raises(ValueError):slew_foot_targets(config,{}, {},dt,rate)


def test_zero_dt_preserves_leg_and_partial_request_coordinates_pair(config):
    current={'fl_hip':.5,'fl_knee':.5}
    assert slew_foot_targets(config,current,{'fl_hip':.6},0,1)==current
    target=slew_foot_targets(config,current,{'fl_hip':.6},.02,1)
    assert set(target)==set(current)
    assert all(abs(target[n]-current[n])<=.02+1e-10 for n in current)


def test_electrical_limit_is_checked(config):
    config['joints']['fl_hip']['zero_deg']=239
    with pytest.raises(ValueError,match='electrical'):
        slew_foot_targets(config,{'fl_hip':0,'fl_knee':.5},{'fl_hip':.2,'fl_knee':.5},.02,1)

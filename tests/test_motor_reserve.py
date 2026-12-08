"""Independent reserve-contract tests; no physical hardware or broad search."""
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
from me193.sim.motor_reserve import ReserveObserver

ROOT=Path(__file__).resolve().parents[1]

def fixture_observer(settle=0):
    model=SimpleNamespace(nu=10,opt=SimpleNamespace(timestep=.002),
        actuator_ctrlrange=np.tile([-2.,2.],(10,1)),
        actuator_gear=np.tile([1.,0,0,0,0,0],(10,1)),
        actuator_gaintype=np.zeros(10),actuator_biastype=np.ones(10),
        actuator_gainprm=np.tile([18.,0,0],(10,1)),
        actuator_biasprm=np.tile([0.,-18.,-.7],(10,1)),
        actuator_forcerange=np.tile([-1.4709975,1.4709975],(10,1)),
        actuator=lambda i:SimpleNamespace(name=f'motor_{i}'))
    data=SimpleNamespace(time=.002,ctrl=np.zeros(10),actuator_length=np.zeros(10),
        actuator_velocity=np.zeros(10),actuator_force=np.zeros(10))
    observer=ReserveObserver(settle_s=settle)
    observer.support=SimpleNamespace(step=lambda *a:None,finish=lambda:{})
    return observer,model,data


def test_target_speed_is_twenty_ms_average_and_held_between_ticks():
    o,m,d=fixture_observer();o.step(m,d)
    for i in range(2,11):d.time=i*.002;o.step(m,d)
    d.time=.022;d.ctrl[:]=.02;d.actuator_length[:]=.02;o.step(m,d)
    assert o.requested_speed==pytest.approx(np.ones(10))
    for i in range(12,21):
        d.time=i*.002;o.step(m,d)
        assert o.requested_speed==pytest.approx(np.ones(10))
    d.time=.042;o.step(m,d)
    assert o.requested_speed==pytest.approx(np.zeros(10))
    assert o.finish()['motor_reserve']['joints']['motor_0']['peak_requested_speed_rad_s']==pytest.approx(1)


def test_raw_unclipped_effort_and_minimum_speed_envelope():
    o,m,d=fixture_observer();o.step(m,d)
    for i in range(2,11):d.time=i*.002;o.step(m,d)
    d.time=.022;d.ctrl[:]=.08;d.actuator_length[:]=.03;d.actuator_velocity[:]=1
    d.actuator_force[:]=.05;o.step(m,d)
    r=o.finish()['motor_reserve']['joints']['motor_9']
    raw=18*.08-18*.03-.7
    available=1.4709975*(1-4/5.8177642)
    assert r['peak_raw_pd_nm']==pytest.approx(abs(raw))
    assert r['peak_utilization']==pytest.approx(abs(raw)/available)
    assert r['peak_applied_nm']==.05


@pytest.mark.parametrize('index',[0,8,9])
def test_all_ten_motors_including_arms_gate_tracking_and_reserve(index):
    o,m,d=fixture_observer();d.ctrl[index]=np.deg2rad(7);o.step(m,d)
    r=o.finish()['motor_reserve']
    assert not r['valid']
    assert not r['gates']['torque_reserve']
    assert not r['gates']['tracking_peak']
    assert not r['gates']['tracking_rms']


def test_startup_is_disclosed_but_not_qualified():
    o,m,d=fixture_observer(.004);d.ctrl[:]=.5;o.step(m,d)
    d.time=.004;d.ctrl[:]=0;o.step(m,d)
    r=o.finish()['motor_reserve']
    assert r['valid']
    assert r['startup_peak_utilization']>1
    assert r['startup_peak_tracking_deg']>6
    assert r['samples']==1


@pytest.mark.parametrize('field,value',[('nu',9),('actuator_gear',np.tile([2.,0,0,0,0,0],(10,1))),('actuator_gaintype',np.ones(10)),('actuator_biastype',np.zeros(10))])
def test_unsupported_actuators_rejected(field,value):
    o,m,d=fixture_observer();setattr(m,field,value)
    with pytest.raises(ValueError):o.step(m,d)


def test_read_only_observer_preserves_real_trial_physics():
    pytest.importorskip('mujoco')
    from me193.sim.runner import run_trial
    gait=json.loads((ROOT/'artifacts/cad_turn_v2/baselines/forward_straight_60s/gait.json').read_text())
    kwargs=dict(model_path=ROOT/'models/cad_mass_v5/robot.xml',duration=1,settle=.5,
        paddle_slew_rad_s=5,initial_sole_clearance_m=.003,control_interval_s=.02)
    expected=run_trial(gait,**kwargs)
    actual=run_trial(gait,observer=ReserveObserver(settle_s=.5),**kwargs)
    report=actual.pop('stability')['motor_reserve']
    assert actual==expected
    assert report['samples']>=250
    assert len(report['joints'])==10

@pytest.mark.parametrize('field',['ctrl','actuator_length','actuator_velocity','actuator_force'])
def test_nonfinite_observation_fails_closed_even_on_last_motor(field):
    o,m,d=fixture_observer();getattr(d,field)[9]=float('nan')
    with pytest.raises(ValueError,match='Nonfinite'):o.step(m,d)

@pytest.mark.parametrize('next_time',[.002,.003,.006])
def test_missing_duplicate_or_off_grid_sample_rejected(next_time):
    o,m,d=fixture_observer();o.step(m,d);d.time=next_time
    with pytest.raises(ValueError,match='contiguous'):o.step(m,d)

@pytest.mark.parametrize('interval',[.001,.003])
def test_control_interval_must_align(interval):
    o,m,d=fixture_observer();o.control_dt=interval
    with pytest.raises(ValueError,match='align'):o.step(m,d)


def test_enforced_previous_step_capacity_is_independent_gate():
    o,m,d=fixture_observer();d.ctrl[9]=.02;m.actuator_forcerange[9]=[-.1,.1];o.step(m,d)
    r=o.finish()['motor_reserve']
    assert r['gates']['torque_reserve']
    assert r['gates']['tracking_rms']
    assert not r['gates']['no_enforced_saturation']
    assert not r['valid']


def test_zero_pd_demand_does_not_permit_no_load_speed():
    o,m,d=fixture_observer();d.actuator_velocity[9]=o.no_load
    d.ctrl[9]=.7*o.no_load/18
    o.step(m,d)
    assert not o.finish()['motor_reserve']['gates']['speeds_below_no_load']

@pytest.mark.parametrize('gate',['torque_reserve','tracking_rms','tracking_peak','speeds_below_no_load','no_enforced_saturation'])
def test_forward_assessment_cannot_promote_any_failed_motor_gate(gate):
    from scripts.optimize_reserve_forward import assess
    metrics=json.loads((ROOT/'artifacts/cad_turn_v2/baselines/forward_straight_60s/metrics.json').read_text())
    o,m,d=fixture_observer();o.step(m,d)
    metrics['stability']['motor_reserve']=o.finish()['motor_reserve']
    assert assess(metrics)['valid']
    metrics['stability']['motor_reserve']['gates'][gate]=False
    result=assess(metrics)
    assert not result['valid'] and result['score']<0

@pytest.mark.parametrize('gate',['torque_reserve','tracking_rms','tracking_peak','speeds_below_no_load','no_enforced_saturation'])
def test_turn_assessment_cannot_promote_any_failed_motor_gate(gate):
    from scripts.optimize_reserve_turns import assess
    metrics=json.loads((ROOT/'Milestone 10/mass_and_turns_v5/turns/left/nominal60/metrics.json').read_text())
    o,m,d=fixture_observer();o.step(m,d)
    metrics['stability']['motor_reserve']=o.finish()['motor_reserve']
    assert assess(metrics,'left',.15)['valid']
    metrics['stability']['motor_reserve']['gates'][gate]=False
    result=assess(metrics,'left',.15)
    assert not result['valid'] and result['score']<0

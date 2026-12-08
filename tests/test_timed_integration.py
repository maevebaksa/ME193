"""Independent aligned-reference observer and isolated-runner checks."""
import hashlib,json
from pathlib import Path
import numpy as np
import pytest
from me193.sim.timed_reference import TimedReserveObserver
from test_motor_reserve import fixture_observer
ROOT=Path(__file__).resolve().parents[1]


def test_perfect_ramp_tracking_uses_aligned_error_and_explicit_slope():
 base,m,d=fixture_observer();o=TimedReserveObserver(settle_s=0);o.support=base.support
 endpoint=np.ones(10)*.1;slope=np.ones(10)*5
 for i in range(1,11):
  d.time=.002*i;d.ctrl[:]=d.actuator_length[:]=5*d.time;d.actuator_velocity[:]=5
  o.set_timed_reference(endpoint,slope,'previous_reference');o.step(m,d)
 result=o.finish()['motor_reserve']
 assert result['rms_tracking_deg']==0 and result['peak_tracking_deg']==0
 assert result['endpoint_rms_tracking_deg']>3
 assert result['gates']['tracking_rms'] and result['gates']['tracking_peak']
 assert not result['gates']['torque_reserve'] # Timing correction does not waive PD torque demand.
 for row in o.rows:
  assert row[5]==pytest.approx(slope)
  assert row[2]==pytest.approx(np.ones(10)*1.4709975*(1-5/5.8177642))
  assert row[0]==pytest.approx(np.ones(10)*-3.5)

@pytest.mark.parametrize('endpoint,slope,mode',[(0,np.zeros(10),'previous_reference'),(np.zeros(10),np.zeros(9),'previous_reference'),(np.zeros(10),np.full(10,np.nan),'previous_reference'),(np.zeros(10),np.zeros(10),'invented')])
def test_malformed_reference_rejected(endpoint,slope,mode):
 with pytest.raises(ValueError):TimedReserveObserver().set_timed_reference(endpoint,slope,mode)


def trial_inputs():
 gait=json.loads((ROOT/'artifacts/cad_motor_reserve_v1/candidate_gaits/forward_grid06.json').read_text())
 return gait,dict(model_path=ROOT/'models/cad_mass_v5/robot.xml',duration=1,settle=.5,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,control_interval_s=.02)

@pytest.mark.parametrize('mode',['previous_reference','measured_angle'])
def test_timed_runner_records_hypothesis_and_preserves_original(mode):
 pytest.importorskip('mujoco')
 from me193.sim.timed_runner import run_trial
 old=ROOT/'me193/sim/runner.py';before=hashlib.sha256(old.read_bytes()).hexdigest()
 gait,kwargs=trial_inputs();result=run_trial(gait,**kwargs,reference_mode=mode)
 assert result['timed_command_hypothesis']==mode
 reserve=result['stability']['motor_reserve']
 assert reserve['reference_mode']==mode and len(reserve['joints'])==10
 assert reserve['samples']>=250
 assert reserve['endpoint_peak_tracking_deg']>=0
 assert hashlib.sha256(old.read_bytes()).hexdigest()==before

@pytest.mark.parametrize('observer',[TimedReserveObserver(settle_s=.4),TimedReserveObserver(settle_s=.5,control_interval_s=.01),TimedReserveObserver(settle_s=.5,stall_nm=2.)])
def test_runner_rejects_mismatched_observer_contract(observer):
 pytest.importorskip('mujoco')
 from me193.sim.timed_runner import run_trial
 gait,kwargs=trial_inputs()
 with pytest.raises(ValueError):run_trial(gait,**kwargs,observer=observer)

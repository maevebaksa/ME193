"""Native target timing and bounded disturbances preserve the nominal runner."""
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from me193.sim.runner import run_trial

ROOT=Path(__file__).resolve().parents[1]
ARCHIVE=ROOT/'artifacts/cad_speed_diagnosis/control_timing/tucked_trot_60s'

@pytest.fixture(scope='module')
def gait():return json.loads((ROOT/'gaits/cad-clearance/four-leg-fast.json').read_text())

def options():return dict(model_path=ROOT/'models/cad_clearance/robot.xml',duration=1.,settle=.3,
    paddle_slew_rad_s=5.,initial_sole_clearance_m=.003)

def archive(name):
    path=ARCHIVE/name
    if not path.exists():pytest.skip('Archived study runner not available in this checkout')
    spec=importlib.util.spec_from_file_location('me193.sim._test_archived_runner',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module.run_trial

@pytest.mark.parametrize('name,interval',[('nominal_runner_at_study.py',None),('controller_rate_runner.py',.02)])
def test_native_controls_exactly_match_archived_nominal_and_50hz_runner(gait,name,interval):
    old=archive(name)(gait,**options())
    new=run_trial(gait,**options(),control_interval_s=interval,force_pulses=None)
    for key in set(old)|set(new):
        if 'sha256' not in key:assert new.get(key)==old.get(key),key

def test_force_pulses_are_world_wrenches_with_exact_bounded_timing_and_overlap(gait):
    import mujoco
    class Capture:
        def __init__(self):self.rows=[]
        def step(self,model,data):
            base=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'base')
            self.rows.append((float(data.time-model.opt.timestep),data.xfrc_applied[base].copy()))
        def finish(self):return {}
    pulses=[dict(start_s=.45,duration_s=.08,force_N=[0,2,0]),
            dict(start_s=.49,duration_s=.02,force_N=[1,0,0],torque_Nm=[0,0,.1])]
    observer=Capture();changed=run_trial(gait,**options(),force_pulses=pulses,observer=observer)
    counts=[0,0]
    for t,wrench in observer.rows:
        expected=np.zeros(6)
        for i,pulse in enumerate(pulses):
            if pulse['start_s']<=t<pulse['start_s']+pulse['duration_s']:
                expected+=np.array(pulse['force_N']+pulse.get('torque_Nm',[0,0,0]));counts[i]+=1
        assert np.allclose(wrench,expected,atol=1e-12)
    assert counts==[40,10]
    baseline=run_trial(gait,**options())
    assert abs(changed['lateral_displacement_m']-baseline['lateral_displacement_m'])>1e-5
    assert changed['force_pulses']==pulses
    assert np.all(observer.rows[-1][1]==0)

@pytest.mark.parametrize('value',[True,0,-.01,.101,float('nan'),float('inf'),'0.02',.001,.003])
def test_invalid_or_unresolvable_control_interval_rejected(gait,value):
    with pytest.raises(ValueError):run_trial(gait,**options(),control_interval_s=value)

@pytest.mark.parametrize('pulse',[
    {'start_s':-1,'duration_s':.1}, {'start_s':0,'duration_s':0},
    {'start_s':True,'duration_s':.1}, {'start_s':0,'duration_s':float('nan')},
    {'start_s':0,'duration_s':.1,'force_N':[0,float('inf'),0]},
    {'start_s':0,'duration_s':.1,'force_N':[1,2],'torque_Nm':[1,2,3,4]},
    {'start_s':0,'duration_s':.1,'force_N':[True,0,0]},
    {'start_s':0,'duration_s':.1,'force_N':None},
    {'start_s':0,'duration_s':.1,'unexpected':1},
])
def test_invalid_pulse_rejected(gait,pulse):
    with pytest.raises(ValueError):run_trial(gait,**options(),force_pulses=[pulse])

@pytest.mark.parametrize('value',[{},'pulse',True])
def test_pulse_container_requires_sequence(gait,value):
    with pytest.raises(ValueError):run_trial(gait,**options(),force_pulses=value)

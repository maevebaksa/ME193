"""Mechanical-clearance checks need extrema at physics rate, including startup."""
import json
from pathlib import Path

import mujoco
import numpy as np

from me193.sim.runner import run_trial


def test_joint_extrema_include_initial_and_every_physics_step(monkeypatch):
    root=Path(__file__).resolve().parents[1]
    gait=json.loads((root/'artifacts/cad_lift_search/crawl_comparison/sources/gaits/cad-bracket/four-leg-fast.json').read_text())
    names=list(gait['joints']);samples=[];original=mujoco.mj_step
    def observe(model,data,*args,**kwargs):
        addresses=[model.jnt_qposadr[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n)] for n in names]
        if not samples:samples.append(data.qpos[addresses].copy())
        result=original(model,data,*args,**kwargs)
        samples.append(data.qpos[addresses].copy())
        return result
    monkeypatch.setattr(mujoco,'mj_step',observe)
    result=run_trial(gait,root/'models/cad_bracket/robot.xml',duration=.12,settle=.04,
                     paddle_slew_rad_s=3,initial_sole_clearance_m=.003)
    data=np.asarray(samples)
    assert len(samples)==61
    assert set(result['joint_position_ranges_rad'])==set(names)
    for i,name in enumerate(names):
        assert result['joint_position_ranges_rad'][name]==[float(data[:,i].min()),float(data[:,i].max())]

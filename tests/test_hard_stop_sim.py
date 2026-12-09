"""Independent stiffness/convergence checks; never clamps simulated state."""
import math
import xml.etree.ElementTree as ET
import numpy as np
import pytest
from scripts.hard_stop_sim import configure_stiff_stops,mujoco


XML='''<mujoco><compiler angle="radian"/><option gravity="0 0 0"/><worldbody>
<body><joint name="test_foot_pin" axis="0 1 0" range="-.5235987756 .5235987756" limited="true"/>
<inertial pos="0 0 0" mass="1" diaginertia=".01 .01 .01"/>
<geom type="sphere" size=".02" contype="0" conaffinity="0"/></body></worldbody></mujoco>'''


@pytest.mark.parametrize('sign',[-1,1])
def test_two_nm_loaded_pin_stays_within_point_one_degree_at_both_timesteps(sign):
    final=[]
    for dt in (.0005,.00025):
        tree=ET.fromstring(XML);settings=configure_stiff_stops(tree,dt,.001)
        model=mujoco.MjModel.from_xml_string(ET.tostring(tree,encoding='unicode'))
        data=mujoco.MjData(model);peak=0.;reaction=0.
        for _ in range(round(1/dt)):
            data.qfrc_applied[0]=sign*2.
            mujoco.mj_step(model,data)
            peak=max(peak,math.degrees(max(0.,abs(float(data.qpos[0]))-.5235987756)))
            for index in range(data.nefc):
                if data.efc_type[index]==mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT:
                    reaction=max(reaction,abs(float(data.efc_force[index])))
        assert peak<=.1
        assert reaction>2.
        assert model.nu==0
        assert settings['activation_margin_deg']==.25
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
        final.append(float(data.qpos[0]))
    assert final[0]==pytest.approx(final[1],abs=1e-6)


@pytest.mark.parametrize('dt,tc',[(.002,.004),(.0005,.0001),(float('nan'),.001)])
def test_reject_unsafe_timing(dt,tc):
    with pytest.raises(ValueError):configure_stiff_stops(ET.fromstring(XML),dt,tc)

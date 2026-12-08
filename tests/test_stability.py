import json
from pathlib import Path

import numpy as np
import pytest

from me193.sim.stability import StabilityObserver,convex_hull,polygon_margin

ROOT=Path(__file__).resolve().parents[1]


def test_contact_hull_ignores_duplicates_and_signed_margin_is_geometric():
    hull=convex_hull([[1,1],[-1,-1],[1,-1],[-1,1],[0,0],[1,1]])
    assert len(hull)==4
    assert polygon_margin([0,0],hull)==pytest.approx(1)
    assert polygon_margin([2,0],hull)==pytest.approx(-1)
    assert polygon_margin([1,0],hull)==pytest.approx(0)
    assert polygon_margin([0,0],convex_hull([[0,0],[1,0],[2,0]])) is None
    assert polygon_margin([0,0],convex_hull([])) is None


def test_symmetric_loaded_contacts_have_correct_force_sign_and_cop():
    mujoco=pytest.importorskip('mujoco')
    geoms=''.join(f'<geom name="{name}_foot" type="box" pos="{x} {y} 0" size=".02 .02 .02" mass=".25"/>'
        for name,x,y in [('fl',.1,.1),('fr',.1,-.1),('rl',-.1,.1),('rr',-.1,-.1)])
    model=mujoco.MjModel.from_xml_string('<mujoco><option timestep=".002"/><worldbody><geom name="ground" type="plane" size="1 1 .1"/><body name="base" pos="0 0 .021"><freejoint/>'+geoms+'</body></worldbody></mujoco>')
    data=mujoco.MjData(model);observer=StabilityObserver(settle_s=.4)
    for _ in range(300):mujoco.mj_step(model,data);mujoco.mj_forward(model,data);observer.step(model,data)
    report=observer.finish();last=observer.rows[-1]
    assert report['robot_mass_kg']==1
    assert last['ground_vertical_force_N']==pytest.approx(9.81,rel=.01)
    assert last['cop_x_m']==pytest.approx(0,abs=1e-8)
    assert last['cop_y_m']==pytest.approx(0,abs=1e-8)
    assert last['loaded_feet']==4
    assert report['com_support']['minimum_m']>.1
    assert report['maximum_mass_weighted_com_error_m']<1e-12
    assert report['no_loaded_foot_fraction']==0
    with pytest.raises(ValueError,match='increasing'):observer.step(model,data)


def test_observer_preserves_all_nominal_physics_metrics_and_writes_optional_trace(tmp_path):
    pytest.importorskip('mujoco')
    from me193.sim.runner import run_trial
    gait=json.loads((ROOT/'gaits/cad-clearance/four-leg-fast.json').read_text())
    kwargs=dict(model_path=ROOT/'models/cad_clearance/robot.xml',duration=1.,settle=.5,
        paddle_slew_rad_s=5,initial_sole_clearance_m=.003)
    expected=run_trial(gait,**kwargs)
    observer=StabilityObserver(settle_s=.5,record_path=tmp_path/'support.csv')
    actual=run_trial(gait,**kwargs,observer=observer)
    report=actual.pop('stability');assert actual==expected
    assert report['samples']>=250 and report['contact_dimensions']==[3]
    assert report['centroid_planar_path_length_m']>=report['max_com_excursion_m']>0
    assert report['robot_mass_kg']==pytest.approx(2.718931254362162)
    assert report['maximum_mass_weighted_com_error_m']<1e-12
    lines=(tmp_path/'support.csv').read_text().splitlines()
    assert 25<=len(lines)<=28
    assert observer.finish()==report


@pytest.mark.parametrize('kwargs',[{'settle_s':float('nan')},{'settle_s':-1},{'load_threshold_N':0}])
def test_bad_observer_parameters_rejected(kwargs):
    with pytest.raises(ValueError):StabilityObserver(**kwargs)

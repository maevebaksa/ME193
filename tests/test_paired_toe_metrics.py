import json
from pathlib import Path
import pytest
from scripts.paired_stop_sim import classify_edge_contact,EpisodeCounter,run_trial

ROOT=Path(__file__).resolve().parents[1]


def test_toe_event_requires_load_pitch_and_front_edge_force():
    assert classify_edge_contact(2.,20.,.9,.1)==(True,True)
    assert classify_edge_contact(.9,20.,.9,.1)==(False,False)
    assert classify_edge_contact(2.,5.,.9,.1)==(False,False)
    assert classify_edge_contact(2.,20.,.5,.5)==(False,False)
    assert classify_edge_contact(2.,-20.,.1,.9)==(False,True)
    assert classify_edge_contact(2.,-20.,.9,.1)==(False,False)


def test_sustained_event_needs_continuous_one_tenth_second():
    counter=EpisodeCounter()
    for i in range(4):counter.update(True,(i+1)*.02,.02)
    assert counter.result()['sustained_events']==0
    counter.update(False,.10,.02)
    for i in range(5):counter.update(True,.12+i*.02,.02)
    result=counter.result()
    assert result['sustained_events']==1
    assert result['first_sustained_event_start_s']==pytest.approx(.10)
    assert result['longest_episode_s']==pytest.approx(.10)


def test_both_limit_models_keep_identical_initial_state_and_gait(tmp_path):
    gait=json.loads((ROOT/'gaits/forward120/recovered-crawl.json').read_text())
    results=[]
    for name,variant in [('original',{}),('sixty',dict(id='hard60',hinge_offsets_deg=[-30,30]))]:
        results.append(run_trial(gait,duration=.4,settle=.2,mu_high=1.8,
            foot_variant=variant,stop_timeconst=.001,record_dir=tmp_path/name))
        assert (tmp_path/name/'toe_trace.csv').exists()
    a,b=results
    assert a['initial_state']==b['initial_state']
    assert a['gait_sha256']==b['gait_sha256']
    assert a['hard_stop']['settings']==b['hard_stop']['settings']
    for result in results:
        for leg,foot in result['hard_stop']['feet'].items():
            assert foot['minimum_pin_angle_deg']<=foot['maximum_pin_angle_deg']
            assert result['feet'][leg]['max_passive_actuator_torque_Nm']==0.
        assert result['toe_contact']['loaded_threshold_N']==1.
    assert a['hard_stop']['feet']['fl']['range_deg']!=b['hard_stop']['feet']['fl']['range_deg']

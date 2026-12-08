"""Reject incomplete or mismatched presentation proof without running physics."""
import copy
import json
from pathlib import Path
import shutil

import pytest
from scripts import package_mass_turn_v5 as package

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'artifacts/cad_turn_v2/exploratory/right_midpoint'

def read(path):return json.loads(path.read_text(encoding='utf-8'))

@pytest.fixture
def winner():
    return dict(direction='right',gait=str((SOURCE/'nominal60/gait.json').relative_to(ROOT)),
        gait_sha256=package.sha(SOURCE/'nominal60/gait.json'),nominal60=str((SOURCE/'nominal60').relative_to(ROOT)),
        video=str((SOURCE/'video30').relative_to(ROOT)),cad_audit=str((SOURCE/'cad_audit/entry_clearance.json').relative_to(ROOT)),
        robustness=str((SOURCE/'robustness/summary.json').relative_to(ROOT)),robustness_failed_cases=[],passed=True,improved=True,
        reference_baseline='artifacts/cad_turn_v2/baselines/right_tight_60s')

@pytest.mark.parametrize('change',[{'model_id':'me193-cad-clearance-v4'}, {'profile_sha256':None},
    {'model_sha256':'incorrect'},{'asset_sha256':{}},{'target_control_interval_s':.002},{'duration_s':10}])
def test_trial_requires_actual_v5_identity_assets_and_protocol(tmp_path,change):
    metrics=read(SOURCE/'nominal60/metrics.json');metrics.update(change)
    (tmp_path/'metrics.json').write_text(json.dumps(metrics));shutil.copy2(SOURCE/'nominal60/gait.json',tmp_path/'gait.json')
    with pytest.raises(ValueError):package.validate_trial(tmp_path,duration=60)

def test_complete_real_robustness_validates_and_disclosed_failures_are_required(winner):
    gait=read(SOURCE/'nominal60/gait.json')
    assert package.validate_robustness(winner,'right',gait)==[]
    bad=copy.deepcopy(winner);bad['robustness_failed_cases']=['nominal']
    with pytest.raises(ValueError,match='Declare every'):package.validate_robustness(bad,'right',gait)

@pytest.mark.parametrize('mutation',['missing_case','false_assessment','hidden_failure_flag'])
def test_mutated_robustness_proof_is_rejected(tmp_path,monkeypatch,winner,mutation):
    summary=read(SOURCE/'robustness/summary.json')
    if mutation=='missing_case':summary['cases'].pop()
    elif mutation=='false_assessment':summary['cases'][0]['signed_yaw_rate_deg_s']+=1
    else:summary['all_cases_pass']=False
    (tmp_path/'summary.json').write_text(json.dumps(summary));shutil.copy2(SOURCE/'robustness/manifest.json',tmp_path/'manifest.json')
    original=package.repository_path
    monkeypatch.setattr(package,'repository_path',lambda value:tmp_path/'summary.json' if value=='mutated-summary' else original(value))
    winner['robustness']='mutated-summary'
    with pytest.raises(ValueError):package.validate_robustness(winner,'right',read(SOURCE/'nominal60/gait.json'))

def test_decoded_video_cannot_claim_wrong_frame_duration(tmp_path,monkeypatch):
    record=read(SOURCE/'video30/video_validation.json');record['frames']=1
    (tmp_path/'video_validation.json').write_text(json.dumps(record));(tmp_path/'gait.mp4').write_bytes(b'test')
    real_sha=package.sha
    monkeypatch.setattr(package,'sha',lambda path:record['movie_sha256'] if path==tmp_path/'gait.mp4' else real_sha(path))
    monkeypatch.setattr(package,'validate_trial',lambda *a,**k:read(SOURCE/'video30/metrics.json'))
    with pytest.raises(ValueError,match='duration/frame'):package.validate_video(tmp_path)

def test_draft_cannot_publish(monkeypatch,tmp_path):
    selection=tmp_path/'artifacts/cad_turn_v2';selection.mkdir(parents=True)
    (selection/'final_selection.json').write_text(json.dumps({'finalized':False}))
    monkeypatch.setattr(package,'ROOT',tmp_path)
    with pytest.raises(ValueError,match='finalized'):package.package()

def test_actual_failed_scenarios_can_be_packaged_only_when_disclosed():
    folder=ROOT/'artifacts/cad_turn_v2/exploratory/right_late'
    winner=dict(robustness=str((folder/'robustness/summary.json').relative_to(ROOT)),
        robustness_failed_cases=['added_hardware_150g','servo_pd_half'])
    assert sorted(package.validate_robustness(winner,'right',read(folder/'gait.json')))==sorted(winner['robustness_failed_cases'])
    winner['robustness_failed_cases']=[]
    with pytest.raises(ValueError,match='Declare every'):package.validate_robustness(winner,'right',read(folder/'gait.json'))

def selection_skeleton():
    return dict(model_id='me193-cad-mass-v5',model_dir='models/cad_mass_v5',
        mass_estimates='artifacts/mass_audit_2026_12_08/printed_mass_estimate.json',studies=[],
        matched_baselines={},winners={},turn_alternatives={},forward_videos={})

def test_selection_cannot_use_v4_baseline_under_v5_header(tmp_path,monkeypatch):
    metrics=read(SOURCE/'nominal60/metrics.json');metrics['model_id']='me193-cad-clearance-v4'
    (tmp_path/'metrics.json').write_text(json.dumps(metrics));shutil.copy2(SOURCE/'nominal60/gait.json',tmp_path/'gait.json')
    original=package.repository_path
    monkeypatch.setattr(package,'repository_path',lambda value:tmp_path if value=='bad-baseline' else original(value))
    data=selection_skeleton();data['matched_baselines']={'right_tight':'bad-baseline'}
    with pytest.raises(ValueError,match='mass model'):package.validate_selection(data)

def test_forward_movie_must_match_its_named_baseline_commands(tmp_path,monkeypatch):
    baseline=ROOT/'artifacts/cad_turn_v2/baselines/forward_fast_60s'
    gait=read(baseline/'gait.json');gait['id']='mismatched-movie'
    (tmp_path/'gait.json').write_text(json.dumps(gait));shutil.copy2(baseline/'metrics.json',tmp_path/'metrics.json')
    original=package.repository_path
    monkeypatch.setattr(package,'repository_path',lambda value:tmp_path if value=='bad-movie' else original(value))
    data=selection_skeleton();data['matched_baselines']={'forward_fast':str(baseline.relative_to(ROOT))};data['forward_videos']={'forward_fast':'bad-movie'}
    with pytest.raises(ValueError,match='different gait'):package.validate_selection(data)

def test_declared_optimizer_counts_must_match_completed_records():
    data=selection_skeleton();data['formal_optimizer_physics_calls']=1
    with pytest.raises(ValueError,match='optimizer count'):package.validate_selection(data)

def test_declared_report_hash_cannot_silently_go_stale():
    data=selection_skeleton();data['source_reports']={'docs/turn-stability-audit.md':'0'*64}
    with pytest.raises(ValueError,match='report hash stale'):package.validate_selection(data)

import copy,json
from pathlib import Path
import pytest
from scripts.package_timed_milestones import validate_numerical_sensitivity
ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT/'artifacts/cad_timed_reserve_v2'

@pytest.fixture(autouse=True)
def recorded_workspace_mapping(monkeypatch):
 selection=json.loads((BASE/'final_selection.json').read_text())
 monkeypatch.setattr('scripts.package_timed_milestones.RECORDED_ROOT',selection['recorded_workspace_root'])

def records(motion='forward'):
 nominal=BASE/'holdouts'/('forward_frequency04_60s'if motion=='forward'else'left_frequency07_60s')
 sensitivity=BASE/'sensitivities'/f'{motion}_timestep001_60s'
 return tuple(json.loads(p.read_text())for p in (sensitivity/'metrics.json',sensitivity/'qualification.json',nominal/'metrics.json'))

@pytest.mark.parametrize('motion',['forward','left'])
def test_actual_recorded_one_ms_variant_changes_only_timestep(motion):
 validate_numerical_sensitivity(*records(motion))

@pytest.mark.parametrize('change',['missing_provenance','wrong_mode','wrong_control','wrong_model_hash','missing_mesh','wrong_profile_hash'])
def test_mutated_sensitivity_proof_fails_closed(change):
 sm,sq,nominal=records()
 if change=='missing_provenance':sq['source_sha256']={}
 elif change=='wrong_mode':sm['timed_command_hypothesis']='measured_angle'
 elif change=='wrong_control':sm['target_control_interval_s']=.002
 elif change=='wrong_model_hash':sm['model_sha256']='0'*64
 elif change=='missing_mesh':sm['asset_sha256'].pop(next(iter(sm['asset_sha256'])))
 else:sm['profile_sha256']='0'*64
 with pytest.raises(ValueError):validate_numerical_sensitivity(sm,sq,nominal)

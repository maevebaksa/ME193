"""Publishing alternatives must preserve commands and reject unsupported claims."""
import json
from pathlib import Path

import pytest

from scripts.publish_passive_gait import main


@pytest.fixture
def publication(tmp_path,monkeypatch):
    source=Path(__file__).resolve().parents[1]/'artifacts/cad_quadruped_bracket'
    study=tmp_path/'study';study.mkdir()
    for name in ('finalist.json','final_selection.json'):
        (study/name).write_bytes((source/name).read_bytes())
    output=tmp_path/'gaits'
    config=tmp_path/'robot.json';config.write_text('unchanged')
    args=['publish','--study',str(study),'--gaits-dir',str(output),
          '--config-output',str(config),'--gait-id','test-alternative',
          '--gait-name','Test alternative','--filename','alternative.json','--no-config']
    monkeypatch.setattr('sys.argv',args)
    return study,output,config,args


def test_alternative_keeps_commands_and_existing_config(publication):
    study,output,config,_=publication
    original=json.loads((study/'finalist.json').read_text())
    main()
    published=json.loads((output/'alternative.json').read_text())
    assert config.read_text()=='unchanged'
    assert published['id']=='test-alternative'
    assert published['name']=='Test alternative'
    assert 'Home/Startup' in published['metadata']['arm_pose_note']
    assert published['metadata']['verified_lift_clear'] is False
    for key in ('model_id','frequency_hz','joints','trajectory'):
        assert published[key]==original[key]


def test_sliding_evidence_cannot_be_published_as_lifting(publication):
    _,output,config,args=publication;args.append('--require-lift')
    with pytest.raises(ValueError,match='Lift publication'):
        main()
    assert not output.exists() and config.read_text()=='unchanged'


def test_short_trial_cannot_be_labeled_long_qualification(publication):
    study,output,_,_=publication
    p=study/'final_selection.json';data=json.loads(p.read_text())
    data['winner']['metrics']['60']['duration_s']=30
    p.write_text(json.dumps(data))
    with pytest.raises(ValueError,match='30 and 60'):
        main()
    assert not output.exists()


def test_published_commands_must_match_certified_trial(publication):
    study,output,_,_=publication
    p=study/'finalist.json';data=json.loads(p.read_text())
    data['trajectory']['frames'][0]['positions']['fl_hip']+=.001
    p.write_text(json.dumps(data))
    with pytest.raises(ValueError,match='commands differ'):
        main()
    assert not output.exists()


def test_different_model_profile_cannot_publish_even_an_alternative(publication):
    study,output,_,args=publication
    profile=study/'wrong-profile.json';profile.write_text(json.dumps({'model_id':'different-model'}))
    args+=['--profile',str(profile)]
    with pytest.raises(ValueError,match='profile model differs'):
        main()
    assert not output.exists()


def test_profile_must_match_recorded_trial_bytes(publication):
    study,output,_,args=publication
    source=Path(__file__).resolve().parents[1]/'models/cad_bracket/profile.json'
    profile=study/'changed-profile.json';data=json.loads(source.read_text())
    data['joints']['rr_knee']['min_rad']=-.4
    profile.write_text(json.dumps(data));args+=['--profile',str(profile)]
    with pytest.raises(ValueError,match='exact qualified model profile'):
        main()
    assert not output.exists()

import json
from pathlib import Path
import pytest
from scripts.apply_observed_directions import apply_patch


def test_observed_directions_preserve_centers_limits_and_are_idempotent(tmp_path):
    source=Path(__file__).resolve().parents[1]/'configs/robot-cad-clearance.json'
    original=json.loads(source.read_text())
    original['joints']['fl_hip']['zero_deg']=121.5
    target=tmp_path/'robot.local.json'
    target.write_text(json.dumps(original))
    changed,backup=apply_patch(target,[11,12,21,42,51,52])
    assert changed==[11,12,21,42,51,52]
    assert json.loads(backup.read_text())==original
    updated=json.loads(target.read_text())
    for name,joint in original['joints'].items():
        expected=dict(joint)
        if joint['id'] in changed: expected['direction'] *= -1
        assert updated['joints'][name]==expected
    assert apply_patch(target,[11,12,21,42,51,52])==([],None)
    assert json.loads(target.read_text())==updated
    assert apply_patch(target,[51])[0]==[]
    with pytest.raises(ValueError):apply_patch(target,[99])

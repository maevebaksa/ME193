"""Known incomplete CAD profiles remain reproducible but cannot start real motion."""
import json
from pathlib import Path

import pytest
from me193.robot.hardware import DryRunHardware,LX16Hardware


@pytest.mark.parametrize('model_id',['me193-cad-v1','me193-cad-passive-v2','me193-cad-bracket-v3'])
def test_retired_cad_models_reject_before_hardware_initialization(model_id):
    config=json.loads((Path(__file__).resolve().parents[1]/'configs/robot-cad-bracket.json').read_text())
    config.update(model_id=model_id,calibrated=True)
    with pytest.raises(ValueError,match='historical CAD profile'):
        LX16Hardware(config)
    simulation=DryRunHardware(config)
    assert simulation.armed is False

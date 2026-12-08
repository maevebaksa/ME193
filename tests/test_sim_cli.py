import json
from pathlib import Path

import pytest


@pytest.mark.parametrize('override,expected',[(None,3.),(4.,4.)])
def test_cli_reproduces_declared_rate_and_explicit_initial_clearance(tmp_path,monkeypatch,override,expected):
    from me193.sim import __main__ as cli
    gait=tmp_path/'gait.json';gait.write_text(json.dumps({'metadata':{'target_slew_rad_s':3.}}))
    calls=[]
    monkeypatch.setattr(cli,'run_trial',lambda *args,**kwargs:calls.append((args,kwargs)) or {})
    argv=['sim','run','--gait',str(gait),'--initial-sole-clearance','.003']
    if override is not None:argv+=['--slew',str(override)]
    monkeypatch.setattr('sys.argv',argv)
    cli.main()
    assert calls[0][1]['paddle_slew_rad_s']==expected
    assert calls[0][1]['initial_sole_clearance_m']==.003


def test_cli_legacy_initialization_remains_default(tmp_path,monkeypatch):
    from me193.sim import __main__ as cli
    gait=tmp_path/'gait.json';gait.write_text('{}')
    calls=[]
    monkeypatch.setattr(cli,'run_trial',lambda *args,**kwargs:calls.append(kwargs) or {})
    monkeypatch.setattr('sys.argv',['sim','run','--gait',str(gait)])
    cli.main()
    assert calls[0]['paddle_slew_rad_s']==1.
    assert calls[0]['initial_sole_clearance_m'] is None

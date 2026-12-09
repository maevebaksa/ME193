import json
from pathlib import Path
import pytest
from scripts.build_recovered_crawl import build


def test_all_shipped_controller_gaits_fit_upload_transport():
    root=Path(__file__).resolve().parents[1]
    for path in (root/'gaits/forward120').glob('*.json'):
        gait=json.loads(path.read_text())
        packet=dict(version=1,id='x'*32,seq=99999999999999999,type='gait_upload',payload={'gait':gait},token='x'*256)
        assert len(json.dumps(packet).encode())<60000,path.name


def test_supported_crawl_packaging_preserves_qualified_motion():
    from scripts.package_supported_crawl import build_controller_gait
    root=Path(__file__).resolve().parents[1]
    original=json.loads((root/'artifacts/walking_balance_audit/candidate.json').read_text())
    gait=build_controller_gait()
    assert gait['frequency_hz']==original['frequency_hz']
    assert gait['metadata']['hardware_validated'] is False
    assert len(gait['trajectory']['frames'])==len(original['trajectory']['frames'])
    for actual,source in zip(gait['trajectory']['frames'],original['trajectory']['frames']):
        assert actual['phase']==source['phase']
        assert actual['positions']==pytest.approx(source['positions'],abs=.00000500001)


def test_controller_upload_fits_udp_and_preserves_motion():
    root=Path(__file__).resolve().parents[1]
    gait=build()
    source=json.loads((root/'artifacts/foot_catch_research/overnight_v1/hillclimber/0423/gait.json').read_text())
    packet=dict(version=1,id='x'*32,seq=99999999999999999,type='gait_upload',payload={'gait':gait},token='x'*256)
    assert len(json.dumps(packet).encode())<60000
    assert gait['frequency_hz']==source['frequency_hz']
    for actual,original in zip(gait['trajectory']['frames'],source['trajectory']['frames']):
        assert actual['phase']==original['phase']
        assert actual['positions']==pytest.approx(original['positions'],abs=.00000500001)

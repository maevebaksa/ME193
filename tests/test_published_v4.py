"""Published CAD-clearance choices retain their verified portable behavior."""
import asyncio
import copy
import json
from pathlib import Path
import threading
from unittest.mock import patch

import pytest

from me193.controller.server import RobotClient
from me193.robot.runtime import RobotRuntime, UDPProtocol
from me193.robot.standing import standing_pose
from me193.shared import validate_gait
from me193.updates import build_bundle, download_gaits

ROOT=Path(__file__).resolve().parents[1]
CHOICES=('four-leg-fast','four-leg-speed','manual-baseline')

def read(path):
    return json.loads((ROOT/path).read_text(encoding='utf-8'))

@pytest.mark.parametrize('choice',CHOICES)
def test_published_choice_matches_verified_source_and_basic_stand(choice,monkeypatch):
    gait=read(f'gaits/cad-clearance/{choice}.json')
    record=read(f'artifacts/cad_lift_search/cad_filtered_optimizer/controller_publication/{choice}/final_selection.json')['winner']
    source=record['source']['gait']
    for key in ('schema_version','model_id','frequency_hz','joints','trajectory'):
        assert gait[key]==source[key]
    assert gait['metadata']['target_slew_rad_s']==source['metadata']['target_slew_rad_s']
    validate_gait(gait)
    config=read('configs/robot-cad-clearance.json');profile=read('models/cad_clearance/profile.json')
    assert config['model_id']==gait['model_id']==profile['model_id']
    assert len(config['joints'])==len(gait['joints'])==10
    for name,spec in config['joints'].items():
        for key in ('min_rad','max_rad'):assert spec[key]==profile['joints'][name][key]
    clock=[0.];runtime=RobotRuntime(config,[gait],clock=lambda:clock[0]);calls=[]
    monkeypatch.setattr(runtime.hardware,'move',lambda positions,duration_ms=50:calls.append((dict(positions),duration_ms)))
    runtime.dispatch('gait_select',{'id':gait['id']});assert not calls
    runtime.dispatch('arm',{});runtime.phase_time=1.23
    runtime.dispatch('home',{});clock[0]=.02;runtime.tick()
    assert calls==[(standing_pose(config),5000)] and runtime.phase_time==0
    low=copy.deepcopy(config);low['gait_slew_rad_s']=gait['metadata']['target_slew_rad_s']-.01
    with pytest.raises(ValueError,match='higher target slew'):RobotRuntime(low,[gait])

def test_final_choices_release_download_actual_udp_roundtrip(tmp_path):
    paths=[ROOT/f'gaits/cad-clearance/{name}.json' for name in CHOICES]
    release=tmp_path/'release'
    build_bundle([ROOT/'gaits/demo-trot.json'],release,additional_paths=paths)
    assets={p.name:'https://github.com/a/b/releases/download/test/'+p.name for p in release.glob('*.json')}
    config=read('configs/robot-cad-clearance.json')
    with patch('me193.updates.check_release',return_value={'assets':assets}),patch('me193.updates._get',side_effect=lambda url:(release/url.rsplit('/',1)[1]).read_bytes()):
        installed=download_gaits('a/b',tmp_path/'downloaded',config['model_id'])
    gaits=[json.loads(p.read_text(encoding='utf-8')) for p in installed]
    assert {g['id'] for g in gaits}=={'clearance-'+n for n in CHOICES}
    assert config['default_gait']=='clearance-four-leg-fast'
    runtime=RobotRuntime(config,[],token='test',gait_dir=tmp_path/'received')
    loop=asyncio.new_event_loop();ready=threading.Event();state={}
    def worker():
        asyncio.set_event_loop(loop)
        async def start():
            state['transport'],_=await loop.create_datagram_endpoint(lambda:UDPProtocol(runtime),local_addr=('127.0.0.1',0))
            ready.set()
        loop.run_until_complete(start());loop.run_forever();loop.close()
    thread=threading.Thread(target=worker,daemon=True);thread.start()
    try:
        assert ready.wait(3)
        client=RobotClient('127.0.0.1',state['transport'].get_extra_info('sockname')[1],'test',timeout=1)
        for gait in gaits:
            assert client.command('gait_upload',{'gait':gait})['ok']
            assert runtime.gaits[gait['id']]==gait
            assert client.command('gait_select',{'id':gait['id']})['ok']
            assert client.command('arm')['ok']
            assert client.command('startup')['ok']
            assert client.command('manual',{'forward':1})['ok']
            assert client.command('disarm')['ok']
        assert len(list((tmp_path/'received').glob('*.json')))==3
    finally:
        if 'transport' in state:loop.call_soon_threadsafe(state['transport'].close)
        loop.call_soon_threadsafe(loop.stop);thread.join(3);runtime.stop()

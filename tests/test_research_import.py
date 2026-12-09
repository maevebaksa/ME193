"""Research data can be imported without modifying or activating the old system."""
import copy,json
from pathlib import Path
import pytest
from me193.robot.runtime import RobotRuntime
from me193.shared import validate_gait
from me193.updates import build_bundle,download_gaits
ROOT=Path(__file__).resolve().parents[1]


def inputs():
 config=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text())
 gait=json.loads((ROOT/'artifacts/cad_motor_reserve_v1/candidate_gaits/forward_grid06.json').read_text())
 return config,gait


def test_old_config_rejects_new_model_without_modifying_it():
 config,gait=inputs();before=copy.deepcopy(config)
 runtime=RobotRuntime(config,[])
 with pytest.raises(ValueError,match='model_id'):runtime.dispatch('gait_upload',{'gait':gait})
 assert config==before and not runtime.armed and not runtime.gaits


def test_explicit_matching_research_config_upload_select_never_moves(tmp_path):
 config,gait=inputs();config['model_id']=gait['model_id'];config['gait_slew_rad_s']=5
 runtime=RobotRuntime(config,[],gait_dir=tmp_path/'received')
 before=copy.deepcopy(runtime.hardware.positions)
 runtime.dispatch('gait_upload',{'gait':gait})
 assert runtime.gait_id is None and not runtime.armed
 runtime.dispatch('gait_select',{'id':gait['id']});runtime.tick()
 assert runtime.gait_id==gait['id'] and not runtime.armed
 assert runtime.hardware.positions==before
 assert len(list((tmp_path/'received').glob('*.json')))==1
 runtime.dispatch('arm',{})
 runtime.dispatch('gait_upload',{'gait':gait})
 assert runtime.armed and runtime.hardware.positions==before


def test_bundle_download_is_data_only_and_exact(tmp_path,monkeypatch):
 _,gait=inputs();source=tmp_path/'source.json';source.write_text(json.dumps(gait))
 assets=tmp_path/'assets';build_bundle([source],assets)
 repo='maevebaksa/ME193';prefix=f'https://github.com/{repo}/releases/download/test/'
 monkeypatch.setattr('me193.updates.check_release',lambda _:dict(assets={name:prefix+name for name in ['gaits.json','manifest.json']}))
 monkeypatch.setattr('me193.updates._get',lambda url:(assets/url.rsplit('/',1)[-1]).read_bytes())
 paths=download_gaits(repo,tmp_path/'isolated-library',gait['model_id'])
 assert len(paths)==1 and validate_gait(json.loads(paths[0].read_text()))==validate_gait(gait)
 packet=dict(version=1,id='0'*32,seq=1234567890123456,type='gait_upload',payload={'gait':gait},token='test')
 assert len(json.dumps(packet).encode())<60000
 with pytest.raises(ValueError,match='model'):download_gaits(repo,tmp_path/'wrong-model','me193-cad-clearance-v4')

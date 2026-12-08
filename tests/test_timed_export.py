import copy,hashlib,json,zipfile
from pathlib import Path
import pytest
from scripts.export_timed_deck import export_library
from me193.robot.hardware import validate_config
from me193.robot.runtime import RobotRuntime
ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'artifacts/cad_motor_reserve_v1/candidate_gaits/forward_grid06.json'

def test_export_preserves_commands_originals_and_demo_only_launcher(tmp_path):
 oldconfig=ROOT/'configs/robot-cad-clearance.json';oldbytes=oldconfig.read_bytes();sourcebytes=SOURCE.read_bytes()
 destination=tmp_path/'separate-demo';archive=export_library({'forward':SOURCE},destination)
 original=json.loads(sourcebytes);exported=json.loads(next((destination/'gaits').glob('*.json')).read_text())
 assert original['trajectory']==exported['trajectory']
 assert original['joints']==exported['joints']
 assert original['frequency_hz']==exported['frequency_hz']
 assert exported['model_id']==original['model_id']
 assert exported['id']!=original['id'] and not exported['metadata']['hardware_qualified']
 config=json.loads((destination/'robot-demo.json').read_text());validate_config(config)
 runtime=RobotRuntime(config,[exported]);assert not runtime.armed and not config['calibrated']
 assert config['gait_slew_rad_s']==5
 launcher=(destination/'launch-demo.sh').read_text()
 assert '--demo --fullscreen' in launcher and '--state-dir "$HOME/.config/me193-timed-6v-experiment"' in launcher
 assert '--config "$bundle_dir/robot-demo.json" --gaits "$bundle_dir/gaits"' in launcher
 assert oldconfig.read_bytes()==oldbytes and SOURCE.read_bytes()==sourcebytes
 checksums=json.loads((destination/'checksums.json').read_text())
 with zipfile.ZipFile(archive) as z:
  assert len(z.namelist())==len(checksums)+1
  for name,digest in checksums.items():assert hashlib.sha256(z.read(destination.name+'/'+name)).hexdigest()==digest
 with pytest.raises(ValueError,match='existing'):export_library({'forward':SOURCE},destination)

@pytest.mark.parametrize('mutation',['model','rate','limit'])
def test_export_refuses_incompatible_research_data_before_creating_output(tmp_path,mutation):
 gait=json.loads(SOURCE.read_text())
 if mutation=='model':gait['model_id']='me193-cad-clearance-v4'
 elif mutation=='rate':gait['metadata']['target_slew_rad_s']=3
 else:gait['trajectory']['frames'][0]['positions']['fl_hip']=2
 source=tmp_path/'bad.json';source.write_text(json.dumps(gait));out=tmp_path/'badexport'
 with pytest.raises(ValueError):export_library({'forward':source},out)
 assert not out.exists()

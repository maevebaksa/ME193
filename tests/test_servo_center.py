"""Software-center changes persist atomically and never issue motor commands."""
import copy,json,math
from pathlib import Path
import pytest
from me193.robot.runtime import RobotRuntime
ROOT=Path(__file__).resolve().parents[1]

@pytest.fixture
def robot(tmp_path,monkeypatch):
 config=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text())
 path=tmp_path/'robot.local.json';path.write_text(json.dumps(config),encoding='utf8')
 runtime=RobotRuntime(config,[],config_path=path)
 calls=[]
 monkeypatch.setattr(runtime.hardware,'move',lambda *args,**kwargs:calls.append((args,kwargs)))
 return runtime,path,calls


def request(runtime,joint='fl_hip',delta=2):
 old=runtime.config['joints'][joint]['zero_deg']
 return dict(joint=joint,zero_deg=old+delta,expected_zero_deg=old)

@pytest.mark.parametrize('direction',[1,-1])
def test_saved_trim_rebases_logical_cache_preserves_electrical_angle_and_no_motion(robot,direction):
 runtime,path,calls=robot;name='fl_hip'
 runtime.config['joints'][name]['direction']=direction
 runtime.hardware.positions[name]=.2
 before=copy.deepcopy(runtime.config);positions=copy.deepcopy(runtime.hardware.positions)
 electrical=before['joints'][name]['zero_deg']+direction*math.degrees(.2)
 payload=request(runtime,name);runtime.dispatch('servo_center',payload)
 assert runtime.config['joints'][name]['zero_deg']==payload['zero_deg']
 assert runtime.hardware.config['joints'][name]['zero_deg']==payload['zero_deg']
 assert runtime.hardware.positions[name]==pytest.approx(.2-direction*math.radians(2))
 assert payload['zero_deg']+direction*math.degrees(runtime.hardware.positions[name])==pytest.approx(electrical)
 assert all(runtime.hardware.positions[n]==v for n,v in positions.items()if n!=name)
 persisted=json.loads(path.read_text());assert persisted==runtime.config
 reloaded=RobotRuntime(persisted,[]);assert reloaded.config['joints'][name]['zero_deg']==payload['zero_deg']
 assert not runtime.armed and not calls

@pytest.mark.parametrize('method',['write_text','replace'])
def test_persistence_failure_leaves_live_configuration_cache_and_original_file_unchanged(robot,monkeypatch,method):
 runtime,path,calls=robot;payload=request(runtime);config=copy.deepcopy(runtime.config);positions=copy.deepcopy(runtime.hardware.positions);original=path.read_bytes()
 def fail(*a,**k):raise OSError('injected persistence failure')
 monkeypatch.setattr(Path,method,fail)
 with pytest.raises(ValueError,match='Could not save servo center'):runtime.dispatch('servo_center',payload)
 assert runtime.config==config and runtime.hardware.config==config
 assert runtime.hardware.positions==positions and path.read_bytes()==original and not calls

@pytest.mark.parametrize('case',['armed','stale','missing_expected','unknown_joint','low_electrical','high_electrical','nan','inf','bool'])
def test_bad_or_unsafe_trim_rejected_without_changes(robot,case):
 runtime,path,calls=robot;payload=request(runtime)
 if case=='armed':runtime.dispatch('arm',{})
 elif case=='stale':payload['expected_zero_deg']-=1
 elif case=='missing_expected':payload.pop('expected_zero_deg')
 elif case=='unknown_joint':payload['joint']='not_a_servo'
 elif case=='low_electrical':payload['zero_deg']=-1
 elif case=='high_electrical':payload['zero_deg']=241
 elif case=='nan':payload['zero_deg']=float('nan')
 elif case=='inf':payload['zero_deg']=float('inf')
 else:payload['zero_deg']=True
 config=copy.deepcopy(runtime.config);positions=copy.deepcopy(runtime.hardware.positions);original=path.read_bytes()
 with pytest.raises((ValueError,KeyError)):runtime.dispatch('servo_center',payload)
 assert runtime.config==config and runtime.hardware.positions==positions
 assert path.read_bytes()==original and not calls


def test_full_updated_configuration_is_validated_not_only_selected_servo(robot):
 runtime,path,calls=robot
 runtime.config['gpio']['valve']=runtime.config['gpio']['pump']
 original=path.read_bytes();before=copy.deepcopy(runtime.config)
 with pytest.raises(ValueError):runtime.dispatch('servo_center',request(runtime))
 assert runtime.config==before and path.read_bytes()==original and not calls

@pytest.mark.parametrize('direction,delta',[(1,2),(-1,-2)])
def test_trim_at_logical_limit_preserves_angle_without_clamping_or_moving(robot,direction,delta):
 runtime,path,calls=robot;name='fl_hip';joint=runtime.config['joints'][name]
 joint['direction']=direction;runtime.hardware.positions[name]=joint['min_rad']
 before=joint['zero_deg']+direction*math.degrees(runtime.hardware.positions[name])
 runtime.dispatch('servo_center',request(runtime,name,delta))
 assert runtime.hardware.positions[name]==pytest.approx(joint['min_rad'])
 assert joint['zero_deg']+direction*math.degrees(runtime.hardware.positions[name])==pytest.approx(before)
 assert not runtime.armed and not calls


def test_center_trim_requires_persistent_configuration_path(robot):
 runtime,path,calls=robot;runtime.config_path=None
 before=copy.deepcopy(runtime.config);positions=copy.deepcopy(runtime.hardware.positions)
 with pytest.raises(ValueError,match='persistent'):runtime.dispatch('servo_center',request(runtime))
 assert runtime.config==before and runtime.hardware.positions==positions and not calls


def test_demo_restart_preserves_trim_without_mutating_source_profile(tmp_path):
 from me193.controller.__main__ import write_demo_drive_config
 config=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text());before=copy.deepcopy(config)
 path=tmp_path/'demo-drive.local.json';write_demo_drive_config(config,path)
 previous=json.loads(path.read_text());previous['joints']['fl_hip']['zero_deg']+=2;previous['joints']['arm_r']['zero_deg']-=1
 path.write_text(json.dumps(previous),encoding='utf8')
 write_demo_drive_config(config,path)
 assert json.loads(path.read_text())==previous and config==before
 write_demo_drive_config(config,path)
 assert json.loads(path.read_text())==previous

@pytest.mark.parametrize('changed',['model_id','direction','limits','calibrated'])
def test_demo_trim_does_not_leak_into_changed_profile(tmp_path,changed):
 from me193.controller.__main__ import write_demo_drive_config
 config=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text());previous=copy.deepcopy(config)
 previous['joints']['fl_hip']['zero_deg']+=2
 path=tmp_path/'demo-drive.local.json';path.write_text(json.dumps(previous),encoding='utf8')
 if changed=='model_id':config['model_id']='different-research-model'
 elif changed=='direction':config['joints']['fl_hip']['direction']*=-1
 elif changed=='limits':config['joints']['fl_hip']['max_rad']-=.01
 else:config['calibrated']=not config['calibrated']
 write_demo_drive_config(config,path)
 assert json.loads(path.read_text())==config


def test_invalid_saved_demo_trim_is_rejected_before_overwriting_file(tmp_path):
 from me193.controller.__main__ import write_demo_drive_config
 config=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text());previous=copy.deepcopy(config)
 previous['joints']['fl_hip']['zero_deg']=0
 path=tmp_path/'demo-drive.local.json';path.write_text(json.dumps(previous),encoding='utf8');before=path.read_bytes()
 with pytest.raises(ValueError):write_demo_drive_config(config,path)
 assert path.read_bytes()==before

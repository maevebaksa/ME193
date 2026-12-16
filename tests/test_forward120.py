import copy
import importlib.util
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import pytest
from me193.robot.standing import standing_pose,UPPER_M,LOWER_M
from me193.shared import validate_gait
from me193.leg_coordinates import outward_sign,planar_fk,MODEL_ID,planar_ik

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('configure_forward120',ROOT/'scripts/configure_forward120.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def test_retarget_preserves_original_foot_paths_timing_arms_and_limits():
    from me193.cad.kinematics import fk
    profile=json.loads((ROOT/'models/cad_clearance/profile.json').read_text())
    for choice,gait in module.make_gaits(ROOT).items():
        old=json.loads((ROOT/f'gaits/cad-clearance/{choice}.json').read_text())
        validate_gait(gait)
        assert gait['frequency_hz']==old['frequency_hz']
        assert gait['trajectory']['period_s']==old['trajectory']['period_s']
        assert len(gait['trajectory']['frames'])==len(old['trajectory']['frames'])
        assert gait['metadata']['allow_turning'] is False
        for frame,source in zip(gait['trajectory']['frames'],old['trajectory']['frames']):
            assert frame['phase']==source['phase']
            for arm in ('arm_l','arm_r'):assert frame['positions'][arm]==source['positions'][arm]
            for leg,item in profile['legs'].items():
                q=frame['positions'];prior=source['positions']
                target=fk(profile,leg,prior[leg+'_hip'],prior[leg+'_knee'])-item['hip_origin_m']
                a=math.hypot(item['knee_vector_m'][0],item['knee_vector_m'][2]);b=math.hypot(item['toe_vector_m'][0],item['toe_vector_m'][2])
                h,k=q[leg+'_hip'],q[leg+'_knee']
                assert outward_sign(leg)*(a*math.cos(h)+b*math.cos(h+k))==pytest.approx(target[0],abs=1e-12)
                assert a*math.sin(h)+b*math.sin(h+k)==pytest.approx(-target[2],abs=1e-12)
                assert 0<=k<=math.radians(120) and abs(h)<=math.radians(120)


@pytest.mark.parametrize('direction',[-1,1])
def test_config_preserves_mapping_and_electrical_bounds(direction):
    original=json.loads((ROOT/'configs/robot-cad-clearance.json').read_text())
    for j in original['joints'].values():j.update(direction=direction,zero_deg=118)
    before=copy.deepcopy(original)
    updated=module.convert_config(original,module.make_gaits(ROOT))
    assert original==before and updated['gpio']==original['gpio']
    for name,j in updated['joints'].items():
        for field in ('zero_deg','direction','id'):assert j[field]==original['joints'][name][field]
        angles=sorted(j['zero_deg']+j['direction']*math.degrees(v) for v in (j['min_rad'],j['max_rad']))
        assert angles==pytest.approx([0,240])
    pose=standing_pose(updated)
    for leg in ('fl','fr','rl','rr'):
        h,k=pose[leg+'_hip'],pose[leg+'_knee']
        assert UPPER_M*math.cos(h)+LOWER_M*math.cos(h+k)==pytest.approx(0,abs=1e-12)
        assert UPPER_M*math.sin(h)+LOWER_M*math.sin(h+k)==pytest.approx(.20)
    assert updated['scripts']['home']==updated['scripts']['startup']
    assert updated['scripts']['home'][0]['duration_s']==5


def test_migration_backup_idempotence_and_reject_impossible_trim(tmp_path):
    (tmp_path/'configs').mkdir();(tmp_path/'gaits').mkdir()
    for folder in ('cad-clearance','forward120'):shutil.copytree(ROOT/'gaits'/folder,tmp_path/'gaits'/folder)
    path=tmp_path/'configs/robot.local.json';path.write_bytes((ROOT/'configs/robot-cad-clearance.json').read_bytes())
    before=path.read_bytes();result=module.migrate(tmp_path)
    assert result['changed'] and Path(result['backup']).read_bytes()==before
    after=path.read_bytes();assert not module.migrate(tmp_path)['changed'] and path.read_bytes()==after
    config=json.loads(before);config['joints']['fl_knee']['zero_deg']=230
    path.write_text(json.dumps(config));bad=path.read_bytes()
    with pytest.raises(ValueError):module.migrate(tmp_path)
    assert path.read_bytes()==bad


def test_cli_writes_forward120_service_without_starting_it(tmp_path):
    repo=tmp_path/'repo with spaces';(repo/'configs').mkdir(parents=True);(repo/'gaits').mkdir()
    for folder in ('cad-clearance','forward120'):shutil.copytree(ROOT/'gaits'/folder,repo/'gaits'/folder)
    shutil.copyfile(ROOT/'configs/robot-cad-clearance.json',repo/'configs/robot.local.json')
    unit=tmp_path/'service.txt'
    result=subprocess.run([sys.executable,str(ROOT/'scripts/configure_forward120.py'),'--repo',str(repo),'--home',str(tmp_path),'--user','robot','--unit-output',str(unit)],capture_output=True,text=True)
    assert result.returncode==0,result.stderr
    text=unit.read_text()
    assert 'gaits' in text and 'forward120' in text and 'cad-clearance' not in text
    assert '--hardware' in text and '--setup' not in text and 'User=robot' in text
    assert 'No hardware or service was started' in result.stdout


def test_all_active_gaits_have_new_model_and_match_generated_bundle():
    expected=module.make_gaits(ROOT)
    legacy=set(expected)
    from scripts.optimize_tall_trot import build as quick, GRID, tall_baseline
    from scripts.build_pivots import pivot
    from scripts.build_banked_trot import bank
    from scripts.build_simple_crawl import build as simple_crawl
    expected['simple-crawl']=simple_crawl()
    from scripts.build_dog_paddle import build as dog_paddle
    expected['dog-paddle']=dog_paddle()
    from scripts.build_inverted import build as inverted
    expected['inverted-trot']=inverted(False)
    expected['inverted-d']=inverted(True)
    from scripts.build_inverted import fast, turn, traction, tight_turn, wide, tucked
    expected['inverted-tucked']=tucked()
    expected['inverted-traction']=traction()
    expected['inverted-tight']=tight_turn()
    expected['inverted-wide']=wide()
    from scripts.build_inverted import high_step_gaits, demo_gaits
    expected.update({g["id"].removeprefix("hardware-outward120-"):g for g in demo_gaits()})
    expected.update({g['id'].removeprefix('hardware-outward120-'):g for g in high_step_gaits()})
    expected['inverted-pivot']=turn()
    expected['inverted-fast']=fast()
    expected['tall-trot']=tall_baseline()
    expected['quick-trot']=quick(GRID[15])
    from scripts.overnight_roll import PICKS, selected
    expected.update({slug:selected(slug) for slug in PICKS})
    from scripts import optimize_roll
    expected['low-roll']=optimize_roll.build(optimize_roll.GRID[optimize_roll.WINNER])
    expected['banked-pivot']=pivot('left',banked=True)
    for side in ('left','right'):
        expected['pivot-'+side]=pivot(side)
        expected['bank-'+side]=bank(side)
    from scripts.build_high_clearance_gait import build
    expected['four-leg-high-clearance']=build(ROOT)
    from scripts.build_passive_foot_crawl import build as build_crawl
    expected['passive-foot-crawl']=build_crawl()
    from scripts.build_recovered_crawl import build as build_recovered
    expected['recovered-crawl']=build_recovered()
    from scripts.package_supported_crawl import build_controller_gait
    expected['supported-crawl']=build_controller_gait()
    assert set(p.stem for p in (ROOT/'gaits/forward120').glob('*.json'))==set(expected)
    for choice,gait in expected.items():
        assert gait['model_id']==MODEL_ID
        assert gait['id']=='hardware-outward120-'+choice
        saved=json.loads((ROOT/f'gaits/forward120/{choice}.json').read_text())
        assert module.equivalent(saved,gait)
        if choice in legacy:
            assert json.loads((ROOT/f'gaits/archive-forward120-global-x/{choice}.json').read_text())['model_id']=='me193-hardware-forward120-v1'


def test_current_physical_directions_and_backward_sampling():
    from me193.shared import sample_gait
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    assert all(j['direction']==(-1 if name.endswith('_hip') else 1) for name,j in config['joints'].items())
    for gait in module.make_gaits(ROOT).values():
        for i in range(288):
            t=i/(288*gait['frequency_hz'])
            reverse=sample_gait(gait,t,'backward')
            assert reverse==sample_gait(gait,-t,'forward')
            for name,q in reverse.items():
                j=config['joints'][name]
                assert 0<=j['zero_deg']+j['direction']*math.degrees(q)<=240
    assert standing_pose(config)==standing_pose(json.loads((ROOT/'configs/robot-forward120-v1.json').read_text()))


@pytest.mark.parametrize('bad',[float('nan'),float('inf'),True])
def test_coordinate_helpers_reject_nonfinite_and_boolean(bad):
    with pytest.raises(ValueError):planar_ik(bad,.2)
    with pytest.raises(ValueError):planar_fk(0,bad)


def test_migration_archives_prior_model_uploaded_files(tmp_path):
    (tmp_path/'configs').mkdir();(tmp_path/'gaits').mkdir()
    for folder in ('cad-clearance','forward120'):shutil.copytree(ROOT/'gaits'/folder,tmp_path/'gaits'/folder)
    (tmp_path/'configs/robot.local.json').write_bytes((ROOT/'configs/robot-cad-clearance.json').read_bytes())
    obsolete=tmp_path/'gaits/forward120/old-upload-hash.json'
    original=(ROOT/'gaits/archive-forward120-global-x/four-leg-fast.json').read_bytes()
    obsolete.write_bytes(original)
    module.migrate(tmp_path)
    assert not obsolete.exists()
    archived=list((tmp_path/'gaits/archive-uploaded-prior-conventions').glob('*old-upload-hash.json'))
    assert len(archived)==1 and archived[0].read_bytes()==original

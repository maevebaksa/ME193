"""Record exact verified-source correspondence for installed v4 choices."""
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
report={}
for name in ('four-leg-fast','four-leg-speed','manual-baseline'):
    path=ROOT/'gaits/cad-clearance'/f'{name}.json'
    source_path=ROOT/'artifacts/cad_lift_search/cad_filtered_optimizer/controller_publication'/name/'final_selection.json'
    gait=json.loads(path.read_text(encoding='utf-8'))
    winner=json.loads(source_path.read_text(encoding='utf-8'))['winner']
    source=winner['source']['gait']
    behavior_keys=('schema_version','model_id','frequency_hz','joints','trajectory')
    assert all(gait[k]==source[k] for k in behavior_keys)
    assert gait['metadata']['target_slew_rad_s']==source['metadata']['target_slew_rad_s']
    report[name]={'id':gait['id'],'path':str(path.relative_to(ROOT)),
        'file_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
        'source_record':str(source_path.relative_to(ROOT)),
        'behavior_equal':True,'target_slew_rad_s':gait['metadata']['target_slew_rad_s'],
        'arm_initial_rad':{n:gait['trajectory']['frames'][0]['positions'][n] for n in ('arm_l','arm_r')},
        'verified_speed_cm_s':{str(d):winner['metrics'][str(d)]['speed_cm_s'] for d in (30,60)}}
(ROOT/'artifacts/cad_validation/controller_publication.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
print(json.dumps(report,indent=2))

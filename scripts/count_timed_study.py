"""Count executed timed-reference experiments without counting reused warm data twice."""
import json
from pathlib import Path
root=Path('artifacts/cad_timed_reserve_v2');formal=json.loads((root/'formal/evaluation_counts.json').read_text())
record=dict(complete=all(v['complete']for v in formal.values()),formal_physics_evaluations=sum(v['completed_optimizer_physics']for v in formal.values()),formal_invalid_ik=sum(v['optimizer_invalid_ik']for v in formal.values()),shared_screen_physics=sum(v['screen_physics']for v in formal.values()),shared_screen_invalid_ik=sum(v['screen_invalid_ik']for v in formal.values()),by_motion=formal,baseline_physics=0,rescue_physics=0,frequency_physics=0,notes=['Complete refers to formal72-call study only; validation/media are counted separately.','Shared screens and fixed-command baselines are excluded from optimizer budgets.','Reused warm observations are not new physics.'])
for folder in ('baselines','grid06_baselines'):
 p=root/folder/'summary.json'
 if p.exists():record['baseline_physics']+=len(json.loads(p.read_text())['rows'])
for kind in ('rescue','frequency'):
 for p in(root/kind).glob('*/complete.json'):
  record[kind+'_physics']+=json.loads(p.read_text())['physics_evaluations']
record['unique_physics_excluding_validation_and_media']=sum(record[k]for k in ('formal_physics_evaluations','shared_screen_physics','baseline_physics','rescue_physics','frequency_physics'))
(root/'accounting.json').write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8')
(root/'study_accounting.json').write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8')
record['paired_timestep_refinement_physics']=sum(json.loads(p.read_text())['physics_evaluations']for p in(root/'paired_refinement').glob('*/complete.json'))
record['unique_physics_excluding_validation_and_media']+=record['paired_timestep_refinement_physics']
for name in ('accounting.json','study_accounting.json'):(root/name).write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8')

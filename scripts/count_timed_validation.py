"""Count completed long holdouts, media reruns and timestep checks separately."""
import json
from pathlib import Path
root=Path('artifacts/cad_timed_reserve_v2');groups={}
for folder in ('holdouts','videos','sensitivities'):
 rows=[]
 for p in sorted((root/folder).rglob('qualification.json')):
  q=json.loads(p.read_text());m=json.loads(p.with_name('metrics.json').read_text())
  rows.append(dict(path=p.parent.as_posix(),kind=q['kind'],qualified=q['qualified'],reference_mode=q['reference_mode'],duration_s=m['duration_s'],failed_gates=[k for k,v in q['assessment']['gates'].items()if not v]))
 groups[folder]=dict(completed=len(rows),qualified=sum(r['qualified']for r in rows),rows=rows)
(root/'validation_accounting.json').write_text(json.dumps(groups,indent=2)+'\n',encoding='utf-8')

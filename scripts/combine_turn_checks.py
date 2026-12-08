"""Combine disjoint completed sensitivity batches without recounting trials."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil

ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,v):p.write_text(json.dumps(v,indent=2,allow_nan=False)+'\n')

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',required=True);parser.add_argument('summaries',nargs='+');args=parser.parse_args()
    out=ROOT/args.out
    if out.exists():raise ValueError('Preserve existing combined evidence')
    cases={};sources=[];identity=None
    for name in args.summaries:
        path=ROOT/name;summary=json.loads(path.read_text());manifest=json.loads((path.parent/'manifest.json').read_text())
        if summary.get('complete') is not True:raise ValueError('Incomplete batch')
        ident=tuple(manifest[k] for k in ('gait_sha256','direction','duration_s','settle_s','control_interval_s','max_excursion_m'))
        if identity is not None and ident!=identity:raise ValueError('Batches used different commands or protocol')
        identity=ident
        sources.append({'summary':name,'sha256':sha(path),'manifest':manifest})
        for item in summary['cases']:
            row=copy.deepcopy(item);name=row['case']
            trial=ROOT/row['trial']
            if not trial.resolve().is_relative_to(ROOT):raise ValueError('External trial')
            if name in cases:
                old=ROOT/cases[name]['trial']
                # Identical repeated nominal references are one case, with every batch retained above.
                if json.loads((old/'gait.json').read_text())!=json.loads((trial/'gait.json').read_text()):raise ValueError('Duplicate case commands differ')
                oldrow={k:v for k,v in cases[name].items() if k!='trial'}
                newrow={k:v for k,v in row.items() if k!='trial'}
                if oldrow!=newrow:raise ValueError('Duplicate case measurements differ')
            else:cases[name]=row
    out.mkdir(parents=True)
    for name,row in cases.items():
        source=ROOT/row['trial'];target=out/'cases'/name
        shutil.copytree(source,target)
        row['original_trial']=row['trial'];row['trial']=target.relative_to(ROOT).as_posix()
    keys=('gait_sha256','direction','duration_s','settle_s','control_interval_s','max_excursion_m')
    write(out/'manifest.json',dict(zip(keys,identity),batches=sources,combined_by=sha(Path(__file__))))
    write(out/'summary.json',{'complete':True,'all_cases_pass':all(r['valid'] for r in cases.values()),'cases':list(cases.values()),'case_count':len(cases)})
    print(json.dumps({'cases':len(cases),'all_cases_pass':all(r['valid'] for r in cases.values())}))

if __name__=='__main__':main()

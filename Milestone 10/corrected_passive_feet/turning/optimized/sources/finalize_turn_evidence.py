"""Check completed turning CAD, controller-rate replay and movie evidence."""
import os
for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS'):os.environ[key]='1'
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts.validate_turning import ROOT,STUDY,replay,path_metrics
from scripts.optimize_turning import assess,write

def normalize(value):
    if isinstance(value,dict):
        return {k:v.replace('\\','/') if k in ('source','trial') and isinstance(v,str) else normalize(v) for k,v in value.items()}
    if isinstance(value,list):return [normalize(v) for v in value]
    return value

def main():
    result={}
    for direction in ('left','right'):
        out=STUDY/'validation'/direction
        assert json.loads((out/'complete.json').read_text())['validation_complete']
        for path in out.glob('*.json'):write(path,normalize(json.loads(path.read_text())))
        selected=json.loads((out/'selected.json').read_text());source=ROOT/selected['trial']/'gait.json'
        gait=json.loads(source.read_text())
        audit_path=STUDY/'cad_audits'/direction/'entry_clearance.json'
        audit=json.loads(audit_path.read_text());samples=audit['samples']
        count=max(1,math.ceil(max(abs(gait['trajectory']['frames'][0]['positions'][n]) for n in ('arm_l','arm_r'))/.05))
        assert audit['phase_samples']==8 and len(samples)==1+(count+1)+16
        assert audit['source_sha256']==hashlib.sha256(source.read_bytes()).hexdigest()
        assert sum(s['stage']=='commanded_cycle' for s in samples)==8
        assert sum(s['stage']=='actual_cycle' for s in samples)==8
        assert not any(s['hits'] or s['new_interferences'] for s in samples)
        audit['scan_complete']=True
        audit['validation_sources']={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in (
            'artifacts/cad_validation/check_full_clearance.py','models/cad_bracket/manifest.json',
            'models/cad_clearance/profile.json','models/cad_clearance/robot.xml')}
        write(audit_path,audit)
        timing=json.loads((out/'timing_50hz_60s/metrics.json').read_text())
        timing_summary=dict(**assess(timing,direction),path=path_metrics(out/'timing_50hz_60s',timing))
        write(out/'timing_summary.json',timing_summary)
        # Compare rendered physics against an independently repeated equal-duration trial.
        replay(gait,out/'nominal_30s',30)
        subprocess.run([sys.executable,str(ROOT/'scripts/inspect_gait_video.py'),
            '--trial',str(out/'video_30s'),'--reference',str(out/'nominal_30s')],check=True)
        for movie in out.glob('alternative_seed*_video_30s'):
            assert (movie/'turn_summary.json').exists(),'Wait for the alternative renderer to finish'
            alternative=json.loads((movie/'gait.json').read_text())
            reference=out/movie.name.replace('video_30s','nominal_30s')
            replay(alternative,reference,30)
            subprocess.run([sys.executable,str(ROOT/'scripts/inspect_gait_video.py'),
                '--trial',str(movie),'--reference',str(reference)],check=True)
        result[direction]=dict(cad_sample_count=len(samples),cad_unintended_intersections=0,
            cad_sampling_complete=True,controller_rate_50hz=timing_summary,
            movie=json.loads((out/'video_30s/video_validation.json').read_text()),
            limitations='Sampled exact-solid checks; no continuous sweep or validated controller entry/exit transition. Research-only command mapping.')
    write(STUDY/'final_evidence_validation.json',result)

if __name__=='__main__':main()

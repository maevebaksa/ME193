"""COM-ranked long checks and, only if needed, four small crawl-balance variants."""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):os.environ[key]='1'
import copy
import hashlib
import json
from pathlib import Path
import shutil
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.run_crawl_comparison import qualified
from me193.shared import validate_gait
from me193.sim.runner import run_trial
BASE=ROOT/'artifacts/cad_lift_search/crawl_comparison'
OUT=BASE/'balance'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def main():
    OUT.mkdir(exist_ok=True)
    report=json.loads((BASE/'summary.json').read_text());hashes=report['manifest']['source_hashes']
    def stable():
        if any(sha(ROOT/name)!=digest for name,digest in hashes.items()):raise RuntimeError('Compared physics/source changed; preserve results and review')
    stable();shutil.copyfile(__file__,OUT/'driver_source.py')
    selected=max((row for row in report['trials'] if row['qualified']),key=lambda row:row['metrics']['speed_m_s'])
    cap=selected['target_slew_rad_s'];extended=next(row for row in report['trials'] if row['arm_pose']=='extended' and row['target_slew_rad_s']==cap)
    manifest=dict(source_summary_sha256=sha(BASE/'summary.json'),source_hashes=hashes,driver_sha256=sha(__file__),
        ranking='Signed whole-body COM speed; cycle-aligned base speed is only a positive guard',
        target_slew_rad_s=cap,initial_sole_clearance_m=.003,settle_s=5.,
        balance_factors=[.96,.98,1.02,1.04],balance_definition='Scale each left-leg joint trajectory deviation from its phase0 value; initial pose, phases and all right-leg/arm targets unchanged. Recompute exact command envelopes.')
    if (OUT/'manifest.json').exists() and json.loads((OUT/'manifest.json').read_text())!=manifest:raise ValueError('Refinement inputs changed')
    write(OUT/'manifest.json',manifest)
    def trial(gait,folder,duration):
        stable();folder.mkdir(parents=True,exist_ok=True)
        if (folder/'metrics.json').exists():return json.loads((folder/'metrics.json').read_text())
        print('Trial',folder.name,flush=True)
        metrics=run_trial(validate_gait(gait),ROOT/'models/cad_bracket/robot.xml',duration=duration,settle=5.,
            paddle_slew_rad_s=cap,initial_sole_clearance_m=.003,record_dir=folder,video=False)
        stable();print('COM',metrics['speed_cm_s'],'yaw',metrics['final_heading_change_deg'],'lateral',metrics['lateral_displacement_m'],'qualified',qualified(metrics),flush=True)
        return metrics
    pair=[]
    for row in (extended,selected):
        folder=BASE/f"{row['arm_pose']}_cap_{cap:g}_60s"
        metrics=trial(row['gait'],folder,60.)
        pair.append(dict(source=row,metrics=metrics,qualified=qualified(metrics),evidence_directory=folder.relative_to(ROOT).as_posix()))
    write(BASE/'com_ranked_60s.json',pair)
    candidates=[];verified=[]
    if not pair[1]['qualified'] and selected['arm_pose']=='tucked':
        for factor in manifest['balance_factors']:
            gait=copy.deepcopy(selected['gait']);gait['id']+='-left-'+str(round(factor*100));gait['metadata']['left_balance_factor']=factor
            frames=gait['trajectory']['frames'];initial=frames[0]['positions']
            for name in ('fl_hip','fl_knee','rl_hip','rl_knee'):
                anchor=initial[name]
                for frame in frames:frame['positions'][name]=anchor+factor*(frame['positions'][name]-anchor)
                values=[frame['positions'][name] for frame in frames]
                gait['joints'][name].update(offset_rad=(max(values)+min(values))/2,amplitude_rad=(max(values)-min(values))/2)
            gait=validate_gait(gait)
            folder=OUT/f'left_{round(factor*100)}_30s';metrics=trial(gait,folder,30.)
            candidates.append(dict(factor=factor,gait=gait,metrics=metrics,qualified=qualified(metrics),evidence_directory=folder.relative_to(ROOT).as_posix()))
        eligible=sorted((row for row in candidates if row['qualified']),key=lambda row:row['metrics']['speed_m_s'],reverse=True)
        for row in eligible:
            folder=OUT/f"left_{round(row['factor']*100)}_60s";metrics=trial(row['gait'],folder,60.)
            verified.append(dict(source=row,metrics=metrics,qualified=qualified(metrics),evidence_directory=folder.relative_to(ROOT).as_posix()))
            # Stop at the first long-qualified candidate in the bounded30s ranking.
            if qualified(metrics):break
    eligible=[row for row in pair+verified if row['qualified']]
    winner=max(eligible,key=lambda row:row['metrics']['speed_m_s']) if eligible else None
    write(OUT/'summary.json',dict(manifest=manifest,matched_pair_60s=pair,balance_30s=candidates,balance_60s=verified,
        winner=winner,published=False,note='No publication. A tucked candidate additionally needs independent CAD clearance approval. All-feet actual lift is separate and is not inferred from speed.'))
    print('Complete; winnerCOM',winner['metrics']['speed_cm_s'] if winner else None,flush=True)


if __name__=='__main__':main()

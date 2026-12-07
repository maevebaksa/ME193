"""Independent coordination sweep; no changes to physics or per-leg path geometry."""
import copy,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.runner import run_trial
from me193.sim.gaits import sample
from me193.sim.quadruped import make_quadruped_gait
from scripts.run_quadruped_study import qualifies as legacy_qualifies

OUT=Path('artifacts/cad_bracket_phase_search');OUT.mkdir(exist_ok=True)
MODEL='models/cad_bracket/robot.xml'
def save(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,indent=2)+'\n')
def qualifies(m):return legacy_qualifies(m) and m.get('feet_never_inverted') is True

def main():
    profile=json.loads(Path('models/cad_bracket/profile.json').read_text())
    baseline=make_quadruped_gait(profile)
    for duration in (30,60):
        folder=Path('artifacts/cad_quadruped_bracket')/f'baseline_{duration}s'
        m=run_trial(baseline,MODEL,duration=duration,settle=5,record_dir=folder)
        print('hand-coded baseline',duration,m['speed_cm_s'],qualifies(m),flush=True)
    source=json.loads(Path('artifacts/cad_quadruped_bracket/optimization/random_0_06.json').read_text())
    original=source['gait'];records=[]
    for i,delta in enumerate((-.2,-.1,-.05,.05,.1,.2)):
        gait=copy.deepcopy(original);gait['id']=f'bracket-rear-phase-{i}'
        for frame in gait['trajectory']['frames']:
            shifted=sample(original,(frame['phase']+delta)/original['frequency_hz'])
            for name in frame['positions']:
                if name.startswith(('rl_','rr_')):frame['positions'][name]=shifted[name]
        gait['metadata']['rear_phase_shift_cycles']=delta
        gait['metadata']['pattern']='four_leg_rear_phase_variant'
        m=run_trial(gait,MODEL,duration=18,settle=3)
        r=dict(source=dict(gait=gait,parameters=dict(rear_phase_shift_cycles=delta)),metrics=m,qualified=qualifies(m))
        records.append(r);save(OUT/f'trial_{i}.json',r)
        print('phase',delta,m['speed_cm_s'],r['qualified'],flush=True)
    candidates=sorted((r for r in records if r['qualified']),key=lambda r:r['metrics']['phase_aligned_base_speed_m_s'],reverse=True)[:2]
    verified=[]
    for i,r in enumerate(candidates):
        metrics={}
        for duration in (30,60):
            m=run_trial(r['source']['gait'],MODEL,duration=duration,settle=5,record_dir=OUT/f'candidate_{i}_{duration}s')
            metrics[str(duration)]=m;print('verify',i,duration,m['speed_cm_s'],qualifies(m),flush=True)
        verified.append(dict(source=r['source'],metrics=metrics,qualified=all(qualifies(m) for m in metrics.values())))
    save(OUT/'summary.json',dict(source='artifacts/cad_quadruped_bracket/optimization/random_0_06.json',trials=records,verified=verified))

if __name__=='__main__':main()

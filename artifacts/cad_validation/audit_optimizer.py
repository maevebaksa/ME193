"""Reconstruct optimizer RNG proposals, updates and histories without physics reruns."""
import copy,hashlib,json,math
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2];folder=ROOT/'artifacts/cad_lift_search/cad_filtered_optimizer'
manifest=json.loads((folder/'manifest.json').read_text())
modelpath=ROOT/'models/cad_clearance/robot.xml'
assert hashlib.sha256(modelpath.read_bytes()).hexdigest()==manifest['model_sha256']
normalized_model_hash=hashlib.sha256(modelpath.read_text().encode()).hexdigest()
screen_paths=[folder/'warm_start.json',*sorted(folder.glob('posture_*.json')),*sorted(folder.glob('family_*.json'))]
screen_paths=[p for p in screen_paths if p.name!='family_screen.json']
screens=[json.loads(p.read_text()) for p in screen_paths]
warm=max([r for r in screens if not r['invalid']],key=lambda r:r['score'])
bounds=copy.deepcopy(manifest['bounds'])
if warm['parameters']['pattern']=='trot':bounds[3]=['duty_factor',.5,.8]
lo=np.array([b[1] for b in bounds]);hi=np.array([b[2] for b in bounds]);span=hi-lo
report=dict(shared_screen_proposals=len(screens),shared_screen_physics=sum(not r['invalid'] for r in screens),
    shared_screen_invalid=sum(r['invalid'] for r in screens),warm_speed_cm_s=warm['metrics']['speed_cm_s'],runs={},curve_data={})
for method in manifest['methods']:
    for seed in manifest['seeds']:
        run=folder/f'{method}_{seed}';state=json.loads((run/'checkpoint.json').read_text())
        rng=np.random.default_rng(193000+seed);best=warm;center=np.array([warm['parameters'][b[0]] for b in bounds]);sd=span*.18
        population=[];history=[max(0,best['score'])];new_history=[];new_best=0.;valid=0;invalid=0;durations=[];trial_indices=[]
        for attempt in range(state['attempts']):
            if method=='random':x=rng.uniform(lo,hi)
            elif method=='hillclimb':x=np.clip(rng.normal(np.array([best['parameters'][b[0]] for b in bounds]),span*.10),lo,hi)
            else:x=np.clip(rng.normal(center,sd),lo,hi)
            record=json.loads((run/f'proposal_{attempt:04d}.json').read_text())
            np.testing.assert_allclose([record['parameters'][b[0]] for b in bounds],x,rtol=0,atol=1e-14)
            if record['invalid']:
                assert record.get('error') and 'metrics' not in record;invalid+=1;continue
            valid+=1;trial_indices.append(attempt);m=record['metrics']
            qualified=bool(not m['fallen'] and m['speed_m_s']>0 and m['phase_aligned_base_speed_m_s']>0 and
                abs(m['final_heading_change_deg'])<=15 and m['maximum_heading_error_deg']<=20 and
                abs(m['lateral_displacement_m'])<=max(.02,.2*m['forward_displacement_m']) and
                m['minimum_joint_limit_margin_rad']>=.02 and m['feet_never_inverted'] and m['foot_lift']['all_feet_lift'])
            assert record['qualified']==qualified
            if qualified:assert record['score']==m['speed_m_s']
            else:assert record['score']<0
            assert m['model_id']==manifest['model_id'] and m['profile_sha256']==manifest['profile_sha256']
            assert m['model_sha256']==normalized_model_hash
            frequency=record['parameters']['frequency_hz'];duration=3+math.ceil(12*frequency)/frequency+.004
            assert record['duration_s']==duration and m['settle_s']==3
            durations.append(duration);population.append((x,record['score']))
            if record['score']>best['score']:best=record
            history.append(max(0,best['score']))
            if qualified:new_best=max(new_best,m['speed_m_s'])
            new_history.append(new_best)
            if method=='cem' and len(population)==6:
                pool=population+[(np.array([best['parameters'][b[0]] for b in bounds]),best['score'])]
                elite=np.array([p[0] for p in sorted(pool,key=lambda p:p[1],reverse=True)[:3]])
                center=elite.mean(axis=0);sd=np.maximum(elite.std(axis=0),span*.035);population=[]
        assert valid==state['completed'] and trial_indices==state['trial_proposals']
        assert rng.bit_generator.state==state['rng_state']
        np.testing.assert_array_equal(history,state['history']);np.testing.assert_array_equal(center,state['center']);np.testing.assert_array_equal(sd,state['sd'])
        assert best['parameters']==state['best']['parameters'] and best['score']==state['best']['score']
        report['runs'][run.name]=dict(physics_evaluations=valid,invalid_proposals=invalid,simulated_seconds=sum(durations),
            best_incumbent_cm_s=history[-1]*100,best_new_proposal_cm_s=new_best*100,history_m_s=history,new_history_m_s=new_history,
            exact_rng_updates_and_history_verified=True)
for method in manifest['methods']:
    rows=[report['runs'][f'{method}_{s}'] for s in manifest['seeds']];n=min(len(r['history_m_s']) for r in rows)
    values=np.array([r['history_m_s'][:n] for r in rows])*100
    report['curve_data'][method]=dict(common_completed_evaluations=n-1,incumbent_mean_cm_s=values.mean(axis=0).tolist(),
        incumbent_population_sd_cm_s=values.std(axis=0,ddof=0).tolist())
report['total_verified_physics_evaluations']=sum(r['physics_evaluations'] for r in report['runs'].values())
report['total_invalid_proposals']=sum(r['invalid_proposals'] for r in report['runs'].values())
if min(r['physics_evaluations'] for r in report['runs'].values())>=12:
    decision=json.loads((folder/'extension_decision.json').read_text())
    old=max(r['history_m_s'][9] for r in report['runs'].values())
    new=max(r['history_m_s'][12] for r in report['runs'].values())
    assert decision['best_at9']==old and decision['best_at12']==new
    assert decision['extended']==(new>old*1.01)
    report['equal_initial_108_budget_verified']=True
    report['extension_decision']=decision
report['study_complete']=(folder/'summary.json').exists()
(ROOT/'artifacts/cad_validation/optimizer_audit.json').write_text(json.dumps(report,indent=2))
print(json.dumps({k:v for k,v in report.items() if k not in ('runs','curve_data')},indent=2))
print({k:(v['physics_evaluations'],v['invalid_proposals']) for k,v in report['runs'].items()})

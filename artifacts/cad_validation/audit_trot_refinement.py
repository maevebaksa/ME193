"""Independent accounting/RNG audit of the separate, single-seed trot refinement."""
from pathlib import Path
import hashlib,json
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
folder=ROOT/'artifacts/cad_lift_search/cad_filtered_optimizer/pattern_comparison_tall'
manifest=json.loads((folder/'manifest.json').read_text(encoding='utf-8'))
summary=json.loads((folder/'summary.json').read_text(encoding='utf-8'))
state=json.loads((folder/'cem_progress.json').read_text(encoding='utf-8'))
screens=json.loads((folder/'paired_screen.json').read_text(encoding='utf-8'))
assert len(screens)==6 and not any(r['invalid'] for r in screens)
for frequency in (.8,1.,1.2):
    a=next(r for r in screens if r['parameters']['pattern']=='crawl' and r['parameters']['frequency_hz']==frequency)
    b=next(r for r in screens if r['parameters']['pattern']=='trot' and r['parameters']['frequency_hz']==frequency)
    allowed={'pattern','duty_factor','phase_offsets'}
    assert {k:v for k,v in a['parameters'].items() if k not in allowed}=={k:v for k,v in b['parameters'].items() if k not in allowed}
best=max((r for r in screens if r['parameters']['pattern']=='trot' and r['qualified']),key=lambda r:r['score'])
bounds=state['bounds'];lo=np.array([b[1] for b in bounds]);hi=np.array([b[2] for b in bounds]);span=hi-lo
center=np.array([best['parameters'][b[0]] for b in bounds]);sd=span*.16;rng=np.random.default_rng(19367)
history=[best['score']];population=[];valid=invalid=0
for attempt in range(state['attempts']):
    x=np.clip(rng.normal(center,sd),lo,hi)
    r=json.loads((folder/f'cem_proposal_{attempt:03d}.json').read_text(encoding='utf-8'))
    np.testing.assert_allclose([r['parameters'][b[0]] for b in bounds],x,atol=1e-14,rtol=0)
    if r['invalid']:invalid+=1;assert r.get('error') and 'metrics' not in r;continue
    valid+=1;population.append((x,r['score']))
    assert r['metrics']['profile_sha256']==manifest['profile_sha256']
    assert r['metrics']['paddle_slew_rad_s']==5 and r['metrics']['initial_sole_clearance_m']==.003
    assert (r['score']==r['metrics']['speed_m_s']) if r['qualified'] else r['score']==-1
    recorded=summary['cem_records'][valid-1]
    assert recorded['optimizer_method']=='trot_cem' and recorded['optimizer_seed']==19367 and recorded['iteration']==valid
    assert recorded['parameters']==r['parameters'] and recorded['metrics']==r['metrics']
    if r['score']>best['score']:best=r
    history.append(best['score'])
    if len(population)==6:
        elite=np.array([p[0] for p in sorted(population+[(np.array([best['parameters'][b[0]] for b in bounds]),best['score'])],key=lambda p:p[1],reverse=True)[:3]])
        center=elite.mean(axis=0);sd=np.maximum(elite.std(axis=0),span*.035);population=[]
assert valid==state['completed']==12 and invalid==0
assert history==state['history_m_s'] and rng.bit_generator.state==state['rng_state']
assert best['parameters']==state['best']['parameters']
assert best['gait']==json.loads((folder/'candidate_0_60s/gait.json').read_text(encoding='utf-8'))
report=dict(paired_screen_physics=6,cem_physics=12,invalid_proposals=invalid,seed=19367,
    separate_from_216_trial_comparison=True,exact_rng_updates_and_history_verified=True,
    initial_screen_speed_cm_s=history[0]*100,best_short_window_speed_cm_s=history[-1]*100,
    history_m_s=history,raw_proposal_label_note='Generic paired-comparison attribution in raw evaluation files; canonical summary records explicitly identify trot_cem and iteration.',
    candidate_gait_sha256=hashlib.sha256((folder/'candidate_0_60s/gait.json').read_bytes()).hexdigest())
(ROOT/'artifacts/cad_validation/trot_refinement_audit.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))

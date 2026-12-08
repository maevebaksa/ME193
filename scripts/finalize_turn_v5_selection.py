"""Select recorded v5 tradeoffs only after every required proof validates."""
import hashlib
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.package_mass_turn_v5 import validate_selection

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def candidate(direction,trial,video,cad,robustness,gait=None):
    summary=json.loads((ROOT/robustness).read_text())
    if summary.get('complete') is not True:raise ValueError('Sensitivity matrix is unfinished')
    gait=gait or trial+'/gait.json'
    failures=[r['case'] for r in summary['cases'] if not r['valid']]
    return dict(direction=direction,gait=gait,gait_sha256=sha(ROOT/gait),nominal60=trial,
        video=video,cad_audit=cad,robustness=robustness,robustness_failed_cases=failures,
        robustness_all_cases_pass=not failures,robustness_cases=len(summary['cases']),
        passed=True,improved=True,qualification='Nominal simulation gates and matched 60 s improvement; scenario failures separately disclosed, not hardware qualification.',
        reference_baseline='artifacts/cad_turn_v2/baselines/'+('left_60s' if direction=='left' else 'right_tight_60s'))

def main():
    destination=ROOT/'artifacts/cad_turn_v2/final_selection.json'
    if destination.exists():raise ValueError('Preserve finalized selection; use an explicitly reviewed revision')
    base='artifacts/cad_turn_v2/'
    left=base+'studies/left_strict/additional_validation/'
    right=base+'studies/right_strict/additional_validation/'
    exploratory=base+'exploratory/'
    data=dict(finalized=False,model_id='me193-cad-mass-v5',model_dir='models/cad_mass_v5',
        mass_estimates='artifacts/mass_audit_2026_12_08/printed_mass_estimate.json',
        studies=[base+'studies/left_strict',base+'studies/right_strict'],
        matched_baselines={k:base+'baselines/'+k+'_60s' for k in ('left','right_tight','right_fast','forward_fast','forward_straight')},
        winners={
            'left':candidate('left',left+'proposal_0032_60s',base+'videos/left_balanced30',base+'final_cad/left_balanced/entry_clearance.json',base+'final_robustness/left_alternative/summary.json'),
            'right':candidate('right',right+'proposal_0040_60s',base+'videos/right_balanced30',base+'final_cad/right/entry_clearance.json',base+'final_robustness/right/summary.json')},
        turn_alternatives={
            'left_tighter':candidate('left',left+'proposal_0023_60s',base+'videos/left30',base+'final_cad/left/entry_clearance.json',base+'final_robustness/left/summary.json'),
            'right_tighter':candidate('right',exploratory+'right_midpoint/nominal60',exploratory+'right_midpoint/video30',exploratory+'right_midpoint/cad_audit/entry_clearance.json',exploratory+'right_midpoint/robustness/summary.json',exploratory+'right_midpoint/gait.json'),
            'right_faster':candidate('right',exploratory+'right_late/nominal_60s',exploratory+'right_late/video30',exploratory+'right_late/cad_audit/entry_clearance.json',exploratory+'right_late/robustness/summary.json',exploratory+'right_late/gait.json')},
        forward_videos={k:base+'videos/'+k+'60' for k in ('forward_fast','forward_straight')},
        research_only=True,formal_optimizer_audit=base+'independent_optimizer_audit.json',
        formal_optimizer_physics_calls=192,warm_observations_separate=16,rejected_ik_proposals=33,
        selection_basis='Choose the balanced nominal speed/excursion tradeoff after independent long holds and sensitivity checks; retain tighter/faster alternatives and all failures. No claim of a global optimum.',
        limitations=[
            'All speeds are simulated. The nominal canopy is the user’s approximate 350 g recollection, not a scale measurement; unknown print orientation and small hardware remain uncertain.',
            'Every included candidate improves nominal 60 s yaw and maximum excursion over its same-model reference. The passed flag describes nominal qualification, not all scenarios or physical hardware.',
            'Read robustness_failed_cases for each candidate. Changed friction, pin/contact response or servo gains can cause lift or drift failures without a fall.',
            'Dynamic COM sometimes leaves the actual loaded-foot hull. No-fall tests, small tilt and bounded pushes do not prove that the real robot cannot tip.',
            'The estimated 6 V torque-speed envelope and servo gains are not measured identification. Recorded mechanical torque/work does not establish electrical consumption, temperature or continuous-duty capability.',
            'Serial-skew checks estimate eight sequential UART commands, excluding measured USB/OS/firmware latency and internal servo interpolation.',
            'CAD verification samples discrete arm entry and commanded/actual poses; it is not a continuous swept-volume or manufactured-tolerance guarantee.',
            'Formal 192 optimizer calls exclude 16 warm observations, 33 rejected IK proposals, longer validation and scenario tests. Reused observations count once.',
            'Existing forward commands were re-evaluated on v5; the resulting speed change is not a new forward-optimizer gain. Older v4 measurements remain explicitly separate.',
            'Research turn trajectories are not automatically installed as calibrated physical turn-angle commands. Personal slide details, real photos and external video posts remain student-supplied.'])
    reports=['docs/mass-audit-2026-12-08.md','docs/turning-v2-study.md','docs/turn-stability-audit.md','docs/component-mass-sources.md']
    data['source_reports']={name:sha(ROOT/name) for name in reports}
    for name in ('left','right'):
        path=ROOT/base/'phase_push_checks'/name/'summary.json'
        if not json.loads(path.read_text()).get('complete'):raise ValueError('Extra support-phase checks unfinished')
    validate_selection(data)
    data['finalized']=True
    data['selection_script_sha256']=sha(Path(__file__))
    destination.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({'finalized':True,'winners':list(data['winners']),'alternatives':list(data['turn_alternatives'])}))

if __name__=='__main__':main()

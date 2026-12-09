"""Causal comparison: identical motion/initial state, only passive stop ranges differ."""
import os
os.environ.setdefault('OMP_NUM_THREADS','1');os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import json,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
from scripts.paired_stop_sim import run_trial
from scripts.optimize_foot_catch import write


def main():
    out=ROOT/'artifacts/hard_stop_research/matched_stops_v1'
    if (out/'manifest.json').exists():raise ValueError('Existing experiment preserved')
    sources={'stop_optimized_screen01':ROOT/'artifacts/hard_stop_research/search_v2/screen/01/gait.json',
             'recovered_controller':ROOT/'gaits/forward120/recovered-crawl.json'}
    write(out/'manifest.json',dict(gaits={n:str(p.relative_to(ROOT)) for n,p in sources.items()},cycles=8,
        only_changed='Original CAD passive pin ranges versus Stand-centered60degree ranges; same stiff stop solver in BOTH.',
        shared=dict(scale=.25,mu_high=1.8,pad_mode='full',settle=3.,timestep=.0005,stop_timeconst=.001),
        outcome='Sustained loaded toe-edge contact, pin motion and stop overtravel. World sole tilt is NOT pin rotation. Physical rubber latch unmodeled.'))
    records=[];start=time.time()
    for name,path in sources.items():
        gait=json.loads(path.read_text());write(out/name/'gait.json',gait);pair=[]
        for case,variant in [('original_stops',{}),('sixty_degree_stops',dict(id='hard60',hinge_offsets_deg=[-30.,30.]))]:
            print(name,case,'start',flush=True)
            m=run_trial(gait,foot_variant=variant,duration=3+8/(gait['frequency_hz']*.25),
                pad_mode='full',mu_high=1.8,timestep=.0005,stop_timeconst=.001,record_dir=out/name/case)
            pair.append(m);records.append(dict(gait=name,case=case,metrics=m))
            write(out/'progress.json',dict(complete=False,elapsed_s=time.time()-start,records=records))
            print(name,case,'done','worldtilt',m['loaded_tilt_peak_deg'],'overtravel',m['hard_stop']['max_overtravel_deg'],flush=True)
        if pair[0]['initial_state']!=pair[1]['initial_state']:
            raise AssertionError('Matched initial state differs; comparison invalid')
        if pair[0]['gait_sha256']!=pair[1]['gait_sha256']:
            raise AssertionError('Gait differs; comparison invalid')
    # Audit the historical failure with ORIGINAL stops now modeled firmly.
    # No false paired claim: old fast gait cannot initialize sole-flat inside
    # the Stand-centered60degree range, so keep this as an original-stop audit.
    gait=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    print('original_fast_firm_stop_audit start',flush=True)
    m=run_trial(gait,foot_variant={},duration=30.,pad_mode='full',mu_high=1.8,
                timestep=.0005,stop_timeconst=.001,record_dir=out/'original_fast_firm_stop_audit')
    records.append(dict(gait='original_fast_audit_only',case='original_stops',metrics=m))
    write(out/'complete.json',dict(complete=True,elapsed_s=time.time()-start,records=records,
        conclusion='Compare toe_contact episodes within each identical-gait pair; no attribution from comparisons across different gaits.'))
    print('COMPLETE',flush=True)


if __name__=='__main__':main()

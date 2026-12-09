"""Matched foot-shape/hinge-stop experiments, independent of the live gait study."""
import os
os.environ.setdefault('OMP_NUM_THREADS','1');os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
from scripts.foot_design_sim import run_trial
from scripts.optimize_foot_catch import write,assessment


def main():
    from scripts.foot_design_variants import VARIANTS
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=ROOT/'artifacts/foot_design_research/run_v1')
    p.add_argument('--deadline',default='2026-12-09T08:00:00-05:00')
    p.add_argument('--variants',nargs='+');p.add_argument('--quick',action='store_true')
    p.add_argument('--variant-file',type=Path,help='JSON mapping of design names to variant definitions')
    args=p.parse_args();out=args.out.resolve();deadline=datetime.fromisoformat(args.deadline).timestamp()
    if (out/'manifest.json').exists():raise ValueError('Preserve existing run; choose a new output directory')
    available=json.loads(args.variant_file.read_text()) if args.variant_file else VARIANTS
    variants={n:available[n] for n in (args.variants or available)}
    from scripts.foot_design_variants import validate_variant
    import re
    for name,variant in variants.items():
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,60}',name):raise ValueError('Invalid design name')
        validate_variant(variant)
    sources=[ROOT/'scripts'/n for n in ('foot_design_sim.py','foot_design_variants.py','test_foot_designs.py')]
    write(out/'manifest.json',dict(deadline=args.deadline,variants=variants,search_isolated=True,
        source_sha256={str(s.relative_to(ROOT)):hashlib.sha256(s.read_bytes()).hexdigest() for s in sources},
        note='Parametric simulated contact geometries and ideal joint stops; not printable CAD or a reproduced physical latch. Fixed reference ankle angles; no world-level clamp.'))
    gaits={name:json.loads((ROOT/f'gaits/forward120/{name}.json').read_text()) for name in ('four-leg-fast','passive-foot-crawl')}
    checkpoint=ROOT/'artifacts/foot_catch_research/overnight_v1/progress.json'
    if checkpoint.exists():
        best=json.loads(checkpoint.read_text()).get('best')
        if best and best.get('joint_limit_mode')=='cad':
            gaits['search_checkpoint']=json.loads((checkpoint.parent/best['label']/'gait.json').read_text())
    reference={n:s['offset_rad'] for n,s in gaits['four-leg-fast']['joints'].items()}
    write(out/'fixed_reference_pose.json',reference)
    for name,g in gaits.items():write(out/'gaits'/f'{name}.json',g)
    records=[];started=time.time()
    def stopped():return time.time()>=deadline or (out/'STOP').exists()
    for name,variant in variants.items():
        for gait_name,gait in gaits.items():
            # Crawl's CAD knee discrepancy is labeled, not silently erased.
            limits='electrical' if gait_name=='passive-foot-crawl' else 'cad'
            for pad in ('full','trimmed'):
                if stopped():break
                label=f'{name}/{gait_name}/{pad}';folder=out/label
                print(label,'start',flush=True)
                try:
                    m=run_trial(gait,foot_variant=variant,reference_hardware_pose=reference,
                        pad_mode=pad,mu_high=1.8,joint_limit_mode=limits,
                        duration=5. if args.quick else max(30.,3+2/(gait['frequency_hz']*.25)),record_dir=folder)
                    a=assessment([m])
                    if limits!='cad' or args.quick:a['qualified']=False
                    r=dict(label=label,variant=name,gait=gait_name,pad=pad,status='simulated',metrics=m,**a)
                except ValueError as error:
                    r=dict(label=label,variant=name,gait=gait_name,pad=pad,status='incompatible',qualified=False,error=str(error))
                records.append(r);write(folder/'result.json',r)
                write(out/'progress.json',dict(complete=False,elapsed_s=time.time()-started,records=records))
                print(label,r['status'],'qualified',r['qualified'],flush=True)
            if stopped():break
        if stopped():break
    import csv
    with (out/'comparison.csv').open('w',newline='') as file:
        writer=csv.writer(file);writer.writerow(['design','gait','pad','status','qualified','speed_m_s','loaded_tilt_deg','body_tilt_deg','torque_utilization','tracking_deg','near_stop_foot_seconds','model_mass_kg','error'])
        for r in records:
            m=r.get('metrics',{});writer.writerow([r['variant'],r['gait'],r['pad'],r['status'],r['qualified'],m.get('speed_m_s'),m.get('loaded_tilt_peak_deg'),m.get('body_tilt_peak_deg'),m.get('torque_utilization_peak'),m.get('tracking_peak_deg'),sum(f.get('near_stop_time_s',0.) for f in m.get('feet',{}).values()),m.get('model_mass_kg'),r.get('error','')])
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,1,figsize=(14,8),sharex=True)
    measured=[r for r in records if r['status']=='simulated']
    labels=[r['label'].replace('/','\n') for r in measured]
    axes[0].bar(range(len(measured)),[r['metrics']['loaded_tilt_peak_deg'] for r in measured]);axes[0].set_ylabel('Peak loaded sole tilt (degrees)')
    axes[1].bar(range(len(measured)),[sum(f['near_stop_time_s'] for f in r['metrics']['feet'].values()) for r in measured]);axes[1].set_ylabel('Summed foot-time near stops (s)')
    axes[1].set_xticks(range(len(labels)),labels,rotation=90,fontsize=5)
    fig.suptitle('Foot shape and fixed hinge-stop hypotheses — not hardware validation');fig.tight_layout();fig.savefig(out/'design_comparison.png');plt.close(fig)
    if measured and not stopped() and not args.quick:
        # Record the highest-scoring tested case, with its failed/passed status.
        selected=max(measured,key=lambda r:(r['qualified'],r['score']))
        write(out/'selected_case.json',selected)
        try:
            run_trial(gaits[selected['gait']],foot_variant=variants[selected['variant']],reference_hardware_pose=reference,
                pad_mode=selected['pad'],mu_high=1.8,joint_limit_mode=selected['metrics']['joint_limit_mode'],
                duration=30.,record_dir=out/'selected_video',video=True)
        except Exception as error:write(out/'selected_video'/'render_error.json',dict(error=str(error)))
    write(out/'complete.json',dict(complete=True,cutoff_reached=stopped(),elapsed_s=time.time()-started,records=records,
          note='Simulation design screen only. Electrical-limit cases and quick tests cannot qualify. Check motor reserve and stop loading, not just foot tilt.'))
    for milestone in ('Milestone 9','Milestone 10'):
        folder=ROOT/milestone/'foot_design_research';folder.mkdir(parents=True,exist_ok=True)
        (folder/'comparison.csv').write_bytes((out/'comparison.csv').read_bytes())
        (folder/'design_comparison.png').write_bytes((out/'design_comparison.png').read_bytes())
        (folder/'READ_ME.txt').write_text('Foot geometry and fixed hinge-limit sensitivity study. Not printable designs or hardware validation. Results and exact geometry assumptions: '+str(out)+'\n',encoding='utf-8')
    print('COMPLETE',len(records),'comparisons',flush=True)


if __name__=='__main__':main()

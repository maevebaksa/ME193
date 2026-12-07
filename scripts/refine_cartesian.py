"""Bounded follow-up search beyond the first Cartesian gait study.

16 random candidates and16 adaptive hill-climbing candidates, with invalid IK
recorded rather than silently clipped or replaced. No model changes.
"""
import json,copy,hashlib,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.cartesian_paddle import make_cartesian_paddle
from me193.sim.runner import run_trial

def write(p,x):Path(p).write_text(json.dumps(x,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def main():
    out=Path('artifacts/cad_cartesian_refinement');out.mkdir(parents=True,exist_ok=True)
    profile=json.loads(Path('models/cad/profile.json').read_text());reference=json.loads(Path('artifacts/cad_cartesian/triangle_02.json').read_text())
    fixed=reference['gait']['trajectory']['frames'][0]['positions'];rear={n:v for n,v in fixed.items() if n.startswith(('rl_','rr_'))};friction=reference['metrics']['pad_friction']
    names=('frequency_hz','stroke_m','lift_m','duty_factor');lo=np.array([.3,.04,.01,.45]);hi=np.array([.8,.08,.025,.7]);rng=np.random.default_rng(7)
    manifest=dict(model_id=profile['model_id'],model_sha256=hashlib.sha256(Path('models/cad/robot.xml').read_bytes()).hexdigest(),seed=7,
        budgets={'random':16,'hillclimb':16},bounds=dict(zip(names,zip(lo.tolist(),hi.tolist()))),front_hip_rad=.03,front_knee_rad=.735,
        rear_pose=rear,pad_friction=friction,paddle_slew_rad_s=1.,trial_duration_s=18.,settle_s=3.,selection_metric='phase_aligned_base_speed_m_s',hardware_validated=False)
    if (out/'manifest.json').exists() and json.loads((out/'manifest.json').read_text())!=json.loads(json.dumps(manifest)):raise ValueError('Refinement inputs changed; select a fresh output directory')
    write(out/'manifest.json',manifest);results=[];best=None
    center=np.array([.374,.0541,.0248,.578]);scale=(hi-lo)*.18
    for method in ('random','hillclimb'):
        if method=='hillclimb' and best is not None:center=np.array([best['parameters'][n] for n in names])
        for i in range(16):
            x=rng.uniform(lo,hi) if method=='random' else (center if i==0 else np.clip(center+rng.normal(0,scale),lo,hi))
            params=dict(zip(names,map(float,x)));path=out/f'{method}_{i:02d}.json'
            if path.exists():record=json.loads(path.read_text())
            else:
                try:
                    gait=make_cartesian_paddle(profile,**params,front_hip_rad=.03,front_knee_rad=.735,rear_pose=rear)
                    metrics=run_trial(gait,'models/cad/robot.xml',duration=18.,settle=3.,pad_friction=friction,paddle_slew_rad_s=1.)
                    record=dict(method=method,iteration=i+1,parameters=params,gait=gait,metrics=metrics,valid=True)
                except ValueError as e:record=dict(method=method,iteration=i+1,parameters=params,valid=False,error=str(e))
                write(path,record)
            results.append(record)
            if record['valid'] and not record['metrics']['fallen']:
                if best is None or record['metrics']['phase_aligned_base_speed_m_s']>best['metrics']['phase_aligned_base_speed_m_s']:
                    best=record
                    if method=='hillclimb':center=np.array([best['parameters'][n] for n in names])
            print(method,i,params,record.get('metrics',{}).get('phase_aligned_base_speed_m_s'),record.get('error'),flush=True)
    if best is None:write(out/'summary.json',dict(manifest=manifest,results=results,status='No upright valid candidate'));return
    write(out/'best_gait.json',best['gait']);verification={}
    for duration in (30,60):
        destination=out/f'best_{duration}s'
        metrics=run_trial(best['gait'],'models/cad/robot.xml',duration=duration,settle=5.,pad_friction=friction,paddle_slew_rad_s=1.,record_dir=destination)
        verification[str(duration)]=metrics
        print('verification',duration,metrics['phase_aligned_base_speed_m_s'],metrics['speed_m_s'],metrics['fallen'],flush=True)
    summary=dict(manifest=manifest,results=results,best_training=best,verification=verification,
        interpretation='Best tested in this finite32-evaluation refinement; no global-optimality claim. Compare sustained metrics against earlier search winners.')
    write(out/'summary.json',summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    values=[];maximum=None
    for r in results:
        if r['valid'] and not r['metrics']['fallen']:maximum=max(maximum if maximum is not None else -float('inf'),r['metrics']['phase_aligned_base_speed_m_s']*100)
        values.append(float('nan') if maximum is None else maximum)
    fig,ax=plt.subplots(figsize=(9,4));ax.plot(np.arange(1,len(values)+1),values,color='#268f9b');ax.axvline(16.5,color='grey',ls='--');ax.set(xlabel='Evaluation (first16 random; last16 hill climb)',ylabel='Best phase-aligned base speed (cm/s)',title='Bounded Cartesian refinement, seed7');ax.grid(alpha=.2);fig.tight_layout();fig.savefig(out/'learning_curve.png',dpi=170);plt.close(fig)

def straighten():
    import itertools
    out=Path('artifacts/cad_cartesian_refinement/straightening');out.mkdir(parents=True,exist_ok=True)
    profile=json.loads(Path('models/cad/profile.json').read_text());reference=json.loads(Path('artifacts/cad_cartesian/triangle_02.json').read_text())
    fixed=reference['gait']['trajectory']['frames'][0]['positions'];rear={n:v for n,v in fixed.items() if n.startswith(('rl_','rr_'))};friction=reference['metrics']['pad_friction']
    base=dict(frequency_hz=.374,stroke_m=.0541,lift_m=.0248,duty_factor=.578,front_hip_rad=.03,front_knee_rad=.735,rear_pose=rear)
    write(out/'manifest.json',dict(base_parameters=base,friction=friction,duration_s=30,settle_s=5,
         criteria='upright positive forward; |yaw|<=15deg; |lateral|<=max(0.02m,0.2*forward_m)',model_id=profile['model_id']))
    results=[]
    for i,(scale,height) in enumerate(itertools.product((.6,.75,.9,1.,1.15),(-.005,0.,.005))):
        path=out/f'trial_{i:02d}.json'
        if path.exists():record=json.loads(path.read_text())
        else:
            try:
                gait=make_cartesian_paddle(profile,**base,left_stroke_scale=scale,left_height_offset_m=height)
                m=run_trial(gait,'models/cad/robot.xml',duration=30,settle=5,pad_friction=friction,paddle_slew_rad_s=1.)
                feasible=not m['fallen'] and m['speed_m_s']>0 and m['phase_aligned_base_speed_m_s']>0 and abs(m['final_heading_change_deg'])<=15 and abs(m['lateral_displacement_m'])<=max(.02,.2*m['forward_displacement_m'])
                record=dict(parameters=dict(left_stroke_scale=scale,left_height_offset_m=height),gait=gait,metrics=m,valid=True,straight_feasible=feasible)
            except ValueError as e:record=dict(parameters=dict(left_stroke_scale=scale,left_height_offset_m=height),valid=False,error=str(e))
            write(path,record)
        results.append(record);m=record.get('metrics',{});print('straight',i,scale,height,m.get('phase_aligned_base_speed_m_s'),m.get('final_heading_change_deg'),m.get('lateral_displacement_m'),record.get('straight_feasible'),record.get('error'),flush=True)
    feasible=[r for r in results if r.get('straight_feasible')]
    chosen=sorted(feasible,key=lambda r:r['metrics']['phase_aligned_base_speed_m_s'],reverse=True)[:3]
    verified=[]
    for index,r in enumerate(chosen):
        m=run_trial(r['gait'],'models/cad/robot.xml',duration=60,settle=5,pad_friction=friction,paddle_slew_rad_s=1.,record_dir=out/f'verification60_{index}')
        okay=not m['fallen'] and m['speed_m_s']>0 and m['phase_aligned_base_speed_m_s']>0 and abs(m['final_heading_change_deg'])<=15 and abs(m['lateral_displacement_m'])<=max(.02,.2*m['forward_displacement_m'])
        verified.append(dict(candidate=r,metrics60=m,straight_feasible60=okay));print('straight60',index,m['phase_aligned_base_speed_m_s'],m['final_heading_change_deg'],m['lateral_displacement_m'],okay,flush=True)
    write(out/'summary.json',dict(trials=results,verification=verified,status='Exploratory steering balance; recommendations require30and60second straightness criteria.'))

def final_report():
    out=Path('artifacts/cad_cartesian_refinement');g=json.loads((out/'finalist.json').read_text())
    thirty=json.loads((out/'finalist_30s/metrics.json').read_text());sixty=json.loads((out/'support_balanced/trial_01/metrics.json').read_text())
    neighbors={scale:json.loads((out/f'support_balanced/trial_{i:02d}/metrics.json').read_text()) for i,scale in enumerate((.96,.98,1.02))}
    def qualifies(m):
        return bool(not m['fallen'] and m['speed_m_s']>0 and m['phase_aligned_base_speed_m_s']>0 and abs(m['final_heading_change_deg'])<=15 and m['maximum_heading_error_deg']<=20 and abs(m['lateral_displacement_m'])<=max(.02,.2*m['forward_displacement_m']) and m['minimum_joint_limit_margin_rad']>=.02)
    summary=dict(finalist='finalist.json',method='Bounded adaptive CAD Cartesian refinement',model_id=g['model_id'],
        hardware_validated=False,friction_measured=False,parameters=dict(g['metadata'],frequency_hz=g['frequency_hz']),
        metrics30=thirty,metrics60=sixty,qualifies30=qualifies(thirty),qualifies60=qualifies(sixty),
        neighbors={str(s):dict(metrics=m,qualifies=qualifies(m)) for s,m in neighbors.items()},
        criteria=dict(endpoint_heading_abs_deg_max=15,maximum_heading_error_deg_max=20,lateral_limit='max(0.02m,0.2*forward_displacement)',minimum_actual_joint_limit_margin_rad=.02,upright=True,positive_centroid_and_phase_aligned_base_speed=True))
    write(out/'final_report.json',summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(1,3,figsize=(13,4));labels=['Left stroke 0.96','Left stroke 0.98','Left stroke 1.02'];colors=['#749baf','#238c98','#ba6660']
    metrics=list(neighbors.values());axs[0].bar(labels,[m['phase_aligned_base_speed_m_s']*100 for m in metrics],color=colors);axs[0].set_ylabel('Phase-aligned base speed (cm/s)')
    axs[1].bar(labels,[abs(m['final_heading_change_deg']) for m in metrics],color=colors);axs[1].axhline(15,color='black',ls='--',label='15deg limit');axs[1].set_ylabel('Absolute endpoint yaw (deg)');axs[1].legend(fontsize=8)
    axs[2].bar(labels,[m['minimum_joint_limit_margin_rad'] for m in metrics],color=colors);axs[2].axhline(.02,color='black',ls='--',label='0.02rad minimum');axs[2].set_ylabel('Minimum actual joint-limit margin (rad)');axs[2].legend(fontsize=8)
    for ax in axs:ax.tick_params(axis='x',labelsize=8);ax.spines[['top','right']].set_visible(False)
    fig.suptitle('Matched 60-second candidates: 0.98 is fastest that passes all criteria');fig.tight_layout();fig.savefig(out/'final_neighbor_comparison.png',dpi=170);plt.close(fig)
    rows=[]
    for duration,m in ((30,thirty),(60,sixty)):
        rows.append(f'| {duration} s | {m["measured_interval_s"]:.3f} s | {m["speed_cm_s"]:.4f} | {100*m["phase_aligned_base_speed_m_s"]:.4f} | {m["final_heading_change_deg"]:.2f}° | {m["maximum_heading_error_deg"]:.2f}° | {m["lateral_displacement_m"]*100:.2f} cm | {m["minimum_joint_limit_margin_rad"]:.5f} rad | {qualifies(m)} |')
    lines=['# Final constrained Cartesian candidate','',
        f'The selected candidate achieved **{sixty["speed_cm_s"]:.3f} cm/s whole-robot centroid speed** over{sixty["measured_interval_s"]:.3f} measured seconds in the CAD-derived MuJoCo model. Phase-aligned base speed was{100*sixty["phase_aligned_base_speed_m_s"]:.3f} cm/s. It remained upright and passed the specified heading, lateral-drift and actual joint-limit-margin checks at both30 and60 seconds. This is the **fastest tested qualifying neighbor**, not a proven global optimum or a hardware measurement.','',
        '| Trial duration | Measured interval | Centroid cm/s | Phase-aligned base cm/s | Final yaw | Maximum heading error | Lateral shift | Actual joint margin | Pass |','|---|---:|---:|---:|---:|---:|---:|---:|---|',*rows,'',
        'Selection required positive centroid and phase-aligned base speed; no fall; absolute endpoint heading≤15°; maximum heading deviation≤20° throughout the measured interval; lateral displacement≤max(2cm,20% of forward displacement); and at least0.02rad actual margin from every assumed joint stop throughout the whole trial, including settling. Faster curved paths and candidates supported by artificial joint-stop constraints were rejected.','',
        '## Exact parameters','',
        f'- Frequency{g["frequency_hz"]}Hz; stroke54.1mm; lift24.8mm; stance duty0.578.','- Alternating front legs; left stroke multiplier0.98, right1.0. Front target-height offsets are both0.','- Front neutral hip+0.03rad and knee+0.735rad relative to the imported CAD pose.','- Fixed rear foot targetx=−0.031m,z=−0.15m, solved by the actual CAD IK. Rear joint commands are listed in the finalist metadata and remain constant for the entire gait. Both arm commands remain constant.','- Target slew limit1rad/s; conservative6V actuator torque-speed envelope.','- Front friction0.8; rear friction0.1; torsional0.005 and rolling0.0001. These coefficients are **unmeasured assumptions**. The user confirmed pad coverage includes the contact edges.','',
        '## Neighbor comparison and interpretation','',
        f'With every other parameter held fixed, left multiplier0.96 passed at{100*neighbors[.96]["phase_aligned_base_speed_m_s"]:.4f}cm/s base speed and{neighbors[.96]["final_heading_change_deg"]:.2f}° final yaw. Multiplier0.98 passed at{100*sixty["phase_aligned_base_speed_m_s"]:.4f}cm/s and{sixty["final_heading_change_deg"]:.2f}°. Multiplier1.02 reached{100*neighbors[1.02]["phase_aligned_base_speed_m_s"]:.4f}cm/s but failed the endpoint-yaw limit ({neighbors[1.02]["final_heading_change_deg"]:.2f}°). The selected0.98 candidate is close to the endpoint threshold; see the separately run friction sensitivity study rather than treating nominal qualification as physical robustness.','',
        'The search changed course when longer evaluations exposed curved motion and loaded recovery strokes. It combined seeded random trials with bounded, geometry-informed posture and balance sweeps. Initial short-duration speed alone was not used to declare the final gait straight. Detailed trial records preserve unsuccessful candidates rather than fabricating a monotonic physical improvement. The original provisional model speeds are not comparable to this final CAD/mass/contact model.','',
        '## Evidence and reproduction','',
        '- Portable trajectory: `artifacts/cad_cartesian_refinement/finalist.json` (root integration assigns the stable release ID).','-30-second annotated video, frames, telemetry and plots: `artifacts/cad_cartesian_refinement/finalist_30s/`.','-60-second telemetry and metrics: `artifacts/cad_cartesian_refinement/support_balanced/trial_01/`.','- Machine-readable report: `final_report.json`; neighboring-candidate chart: `final_neighbor_comparison.png`.','',
        '```sh','python -m me193.sim run --gait artifacts/cad_cartesian_refinement/finalist.json --model models/cad/robot.xml --duration60 --settle5 --slew1 --friction-scenario rear_low_drag --out artifacts/cad_cartesian_refinement/reproduction --video','```','',
        'The robot uses estimated CAD masses, homogeneous printed-material inertia and simplified collision proxies. Hardware remains unvalidated: actual servo calibration, foot clearance, friction and actuator behavior are not established by these deterministic runs.']
    text='\n'.join(lines)
    for a,b in [('over54','over 54'),('was1','was 1'),('both30','both 30'),('and60','and 60'),('heading≤','heading ≤'),('deviation≤','deviation ≤'),('displacement≤','displacement ≤'),('least0','least 0'),('Frequency0','Frequency 0'),('stroke54','stroke 54'),('lift24','lift 24'),('duty0','duty 0'),('multiplier0','multiplier 0'),('right1','right 1'),('both0','both 0'),('hip+','hip +'),('knee+','knee +'),('targetx','target x'),('limit1','limit 1'),('conservative6','conservative 6'),('friction0','friction 0'),('torsional0','torsional 0'),('rolling0','rolling 0'),('at1','at 1'),('and−','and −'),('reached2','reached 2'),('selected0','selected 0'),('-30','- 30'),('-60','- 60'),('--duration60','--duration 60'),('--settle5','--settle 5'),('--slew1','--slew 1')]:text=text.replace(a,b)
    import re
    text=re.sub(r'(?<=\d)(cm/s|rad/s|rad|mm|cm|Hz|V)\b',r' \1',text)
    text=text.replace('and-','and -').replace('Multiplier0','Multiplier 0').replace('Multiplier1','Multiplier 1').replace(',20%',', 20%').replace('m,z=','m, z=')
    (out/'FINAL_REPORT.md').write_text(text+'\n',encoding='utf-8')
    print(json.dumps(dict(qualifies30=summary['qualifies30'],qualifies60=summary['qualifies60'],centroid_speed_cm_s=sixty['speed_cm_s'])),flush=True)

if __name__=='__main__':
    if '--final-report' in sys.argv:final_report()
    elif '--speed-search' in sys.argv:main()
    else:straighten()

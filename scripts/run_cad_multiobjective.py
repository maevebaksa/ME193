# HISTORICAL rigid-foot workflow. Current physics: run_quadruped_study.py, run_passive_extras.py and build_milestone_folders.py.
"""Matched single-seed speed-only versus energy/impact-weighted CAD searches."""
from pathlib import Path
import copy,json,sys,hashlib
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.paddle import make_paddle_gait,FRICTION_SCENARIOS
from me193.sim.optimize import optimize
from me193.sim.runner import run_trial

def write(path,data):Path(path).write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def main():
    out=Path('artifacts/cad_multiobjective');out.mkdir(parents=True,exist_ok=True)
    profile=json.loads(Path('models/cad/profile.json').read_text());selected=Path('artifacts/cad_runs_sliding/best_gait.json')
    if (out/'manifest.json').exists():
        previous=json.loads((out/'manifest.json').read_text())
        if previous['model_sha256']!=hashlib.sha256(Path('models/cad/robot.xml').read_bytes()).hexdigest():raise ValueError('Model changed; archive the previous comparison before rerunning')
        gait=previous['posture_gait'];source=previous['posture_source']
    elif selected.exists():gait=json.loads(selected.read_text());source=str(selected)
    else:
        runs=[(p,json.loads(p.read_text())) for p in Path('artifacts/cad_runs_sliding/optimization').glob('*_*.json')]
        if runs:
            p,r=max(runs,key=lambda pair:pair[1]['best']['score']);gait=r['best']['gait'];source=str(p)+' best.gait'
        else:gait=make_paddle_gait(profile);source='default CAD profile'
    for leg,data in gait['paddle']['legs'].items():
        profile['joints'][data['hip']]['neutral_rad']=data['hip_neutral_rad'];profile['joints'][data['knee']]['neutral_rad']=data['knee_contact_rad']
    rear={n:v for n,v in gait['paddle']['fixed_joints'].items() if n.startswith(('rl_','rr_'))};arm={n:v for n,v in gait['paddle']['fixed_joints'].items() if n.startswith('arm_')}
    mode=gait['paddle']['mode'];scenario=FRICTION_SCENARIOS['rear_sliding'];friction={name:scenario['front' if leg.startswith('f') else 'rear'] for leg,name in profile['foot_geoms'].items()}
    factory=lambda p:make_paddle_gait(profile,p,mode=mode,rear_pose=rear,arm_pose=arm)
    bounds=(('frequency_hz','stroke_rad','lift_rad','duty_factor'),[.2,.15,.1,.45],[.8,.65,.7,.75])
    manifest=dict(model_id=profile['model_id'],model_sha256=hashlib.sha256(Path('models/cad/robot.xml').read_bytes()).hexdigest(),
        posture_source=source,posture_gait=gait,method='hillclimb',seed=4,iterations=12,training_duration_s=5.,verification_duration_s=10.,
        settle_s=1.,rear_joints_constant=True,pad_friction=friction,friction_measured=False,paddle_slew_rad_s=1.,hardware_validated=False)
    write(out/'manifest.json',manifest);results={}
    for label,weights in [('speed_only',(0.,0.)),('energy_impact',(.001,.00001))]:
        print('Optimizing',label,flush=True)
        result=optimize('hillclimb',12,4,model_path='models/cad/robot.xml',duration=5.,gait_factory=factory,parameter_bounds=bounds,
            energy_weight=weights[0],impact_weight=weights[1],trial_options=dict(settle=1.,pad_friction=friction,paddle_slew_rad_s=1.))
        write(out/(label+'.json'),result)
        metrics=run_trial(result['best']['gait'],'models/cad/robot.xml',duration=10.,settle=1.,record_dir=out/label,pad_friction=friction,paddle_slew_rad_s=1.)
        results[label]=dict(training=result['best'],verification=metrics,objective=result['objective'])
    write(out/'comparison.json',results)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,3,figsize=(13,4))
    for label,color in [('speed_only','#258f9a'),('energy_impact','#df8b29')]:
        r=json.loads((out/(label+'.json')).read_text());axes[0].plot([h['iteration'] for h in r['history']],[h['best_speed_m_s']*100 if h['best_speed_m_s'] is not None else float('nan') for h in r['history']],label=label,color=color)
    labels=['Speed only','Energy + impact'];metrics=[results[k]['verification'] for k in ('speed_only','energy_impact')]
    axes[1].bar(labels,[m['absolute_mechanical_work_J']/m['measured_interval_s'] for m in metrics],color=['#258f9a','#df8b29']);axes[2].bar(labels,[m['peak_ground_contact_force_N'] for m in metrics],color=['#258f9a','#df8b29'])
    axes[0].set(xlabel='Evaluation',ylabel='Best upright speed (cm/s)',title='Training: single seed 4');axes[0].legend(fontsize=8)
    axes[1].set(ylabel='Absolute mechanical work / time (W)',title='10-second verification');axes[2].set(ylabel='Peak ground contact force (N)',title='10-second verification')
    for ax in axes:ax.spines[['top','right']].set_visible(False);ax.grid(axis='y',alpha=.2);ax.set_axisbelow(True)
    fig.tight_layout();fig.savefig(out/'comparison.png',dpi=160);plt.close(fig)
    rows=[]
    for label in results:
        m=results[label]['verification'];rows.append(f'| {label} | {m["speed_cm_s"]:.4f} | {m["absolute_mechanical_work_J"]:.3f} | {m["absolute_mechanical_work_J"]/m["measured_interval_s"]:.3f} | {m["peak_ground_contact_force_N"]:.3f} | {m["fallen"]} |')
    text='\n'.join(['# CAD multiobjective comparison','','Two actual MuJoCo hill-climbing runs used the same seed4, twelve evaluations, parameter bounds, initial posture, rear-sliding contact assumptions and5-second training horizon. Front legs paddle; rear and arm commands remain fixed. Hill-climber trajectories can diverge after an objective changes an accepted candidate. This is a small single-seed experiment, not evidence of statistical superiority.','',
        'The score is `forward_speed_m_s - energy_weight × abs_mechanical_work_J / measured_interval_s - impact_weight × peak_ground_contact_force_N - fall_penalty - lateral_penalty`. The speed-only condition sets both new weights to0; the weighted condition uses0.001 and0.00001. Both retain the same fall and lateral-drift penalties. The weights define an engineering tradeoff, not a physical unit conversion. Mechanical work is not electrical battery consumption; peak contact force is not an integrated impact impulse.','',
        '| Search objective | Verify speed(cm/s) | Absolute work(J) | Mean absolute mechanical power(W) | Peak ground force(N) | Fell |','|---|---:|---:|---:|---:|---|',*rows,'',
        ('Both objectives selected the same gait in this small experiment; the added weights produced no measured energy or impact improvement.' if results['speed_only']['training']['parameters']==results['energy_impact']['training']['parameters'] else 'The objectives selected different gaits; interpret each individual metric rather than presuming all objectives improved.'),'',
        'Verification trials last10 seconds including1 second settling, and are separate from winner selection. Positive/negative forward displacement and failed motion are retained exactly as measured. A lower weighted score penalty does not guarantee that each separate metric improves on longer verification.','',
        f'Frozen posture source: `{source}`. The complete copied gait and model hash are in `artifacts/cad_multiobjective/manifest.json`. Front friction0.8 and rear friction0.25 are exploratory assumptions, not measurements. The profile supplies the real CAD geometry and approximate mass properties; the runner applies the configured6V servo envelope.','',
        'These runs use flat terrain. Separate obstacle scenarios elsewhere in the project place a block at x=0.5m; merely enabling that environment does not establish that the robot reached or crossed the obstacle. No obstacle-traversal claim is made here.','',
        'Reproduce from the repository root: `python scripts/run_cad_multiobjective.py`. Per-evaluation histories, each selected gait,10-second telemetry and plots, and the comparison figure are under `artifacts/cad_multiobjective/`.'])
    for a,b in [('seed4','seed 4'),('and5','and 5'),('to0','to 0'),('uses0','uses 0'),('and0','and 0'),('last10','last 10'),('including1','including 1'),('friction0','friction 0'),('configured6','configured 6'),('gait,10','gait, 10')]:text=text.replace(a,b)
    Path('docs/cad-multiobjective.md').write_text(text+'\n',encoding='utf-8');print(json.dumps({k:v['verification']['speed_cm_s'] for k,v in results.items()}),flush=True)

if __name__=='__main__':main()

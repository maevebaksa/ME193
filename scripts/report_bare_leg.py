"""Create slide-ready comparison evidence from completed bare-leg trials."""
import csv
import json
from pathlib import Path
import shutil
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'.sim-deps'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def build_final(out):
    out=Path(out);root=out.parent
    complete=json.loads((out/'complete.json').read_text())
    if not complete.get('complete'):raise ValueError('Finish final comparisons first')
    records=json.loads((root/'run_v2/comparisons.json').read_text())+complete['comparisons']
    by={r['label']:r for r in records if 'metrics' in r}
    folders={name:(out/'comparison'/name if (out/'comparison'/name/'metrics.json').exists() else root/'run_v2/comparison'/name) for name in by}
    names=['supported_hinged_mu06','supported_bare_mu06','supported_hinged_pads_mu18','fast_hinged_mu06','fast_bare_mu06','lowerlean_bare_mu06','slow_bare_mu06','fast_bare_mu035','fast_bare_mu08']
    names=[n for n in names if n in by]
    labels=['\n'.join(n.split('_')) for n in names]
    fig,axes=plt.subplots(3,1,figsize=(13,10),sharex=True)
    for ax,key,scale,title in zip(axes,['speed_m_s','roll_min_deg','torque_utilization_peak'],[100,1,1],['Forward speed (cm/s)','Minimum overall roll (degrees; negative = left down)','Peak requested / available torque']):
        vals=[by[n]['metrics'][key]*scale for n in names]
        bars=ax.bar(labels,vals,color=['#087f5b' if by[n]['qualified'] else '#b03a48' for n in names]);ax.bar_label(bars,fmt='%.2f',padding=2)
        ax.set_title(title);ax.grid(axis='y',alpha=.2)
        if key=='torque_utilization_peak':ax.axhline(.85,color='black',ls='--',lw=1,label='Qualification limit');ax.legend()
    axes[-1].tick_params(axis='x',labelsize=7)
    fig.suptitle('Four-cycle fine-step comparisons — green passes all limits; red fails at least one')
    fig.tight_layout(rect=[0,0,1,.97]);fig.savefig(out/'comparison.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,1,figsize=(10,7))
    for ax,study in zip(axes,['run_v2','support_stage_v1']):
        history=json.loads((root/study/'progress.json').read_text())['history'];best=None;xs=[];ys=[]
        for i,r in enumerate(history,1):
            if 'metrics' not in r:continue
            speed=100*r['metrics']['speed_m_s'];passed=r.get('qualified',False)
            ax.scatter(i,speed,c='#087f5b' if passed else '#b03a48',marker='o' if passed else 'x')
            if passed:best=speed if best is None else max(best,speed)
            if best is not None:xs.append(i);ys.append(best)
        ax.plot(xs,ys,color='#087f5b',label='Best passing short-run speed')
        ax.set(title='Initial crawl search' if study=='run_v2' else 'Support-transfer search',xlabel='Candidate evaluation',ylabel='Speed (cm/s)');ax.grid(alpha=.2);ax.legend()
    fig.suptitle('Seeded random search + hill climbing; red crosses failed constraints')
    fig.tight_layout(rect=[0,0,1,.96]);fig.savefig(out/'learning_curves.png',dpi=170);plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(11,8))
    for ax,name in zip(axes,['fast_hinged_mu06','fast_bare_mu06','lowerlean_bare_mu06']):
        folder=folders[name];rows=[r for r in csv.DictReader((folder/'trace.csv').open()) if float(r['time_s'])>=3]
        times=[float(r['time_s'])-3 for r in rows];freq=by[name]['effective_frequency_hz']
        swing=[((t*freq+.75)%1)>=.8 for t in times]
        ax.plot(times,[float(r['signed_roll_deg']) for r in rows],color='#117a8b')
        ax.fill_between(times,0,1,where=swing,transform=ax.get_xaxis_transform(),color='#f3ab3c',alpha=.2,label='Planned rear-left swing')
        ax.axhline(0,color='black',lw=.6);ax.set(title=name.replace('_',' '),ylabel='Roll (deg)',xlabel='Walking time (s)');ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('Left lean remains distinguishable from sideways drift; negative roll = left down')
    fig.tight_layout(rect=[0,0,1,.96]);fig.savefig(out/'signed_roll_comparison.png',dpi=170);plt.close(fig)
    fig,ax=plt.subplots(figsize=(10,5))
    for name in ['fast_hinged_mu06','fast_bare_mu06','lowerlean_bare_mu06']:
        rows=[r for r in csv.DictReader((folders[name]/'trace.csv').open()) if float(r['time_s'])>=3]
        ax.plot([float(r['time_s'])-3 for r in rows], [100*(float(r['com_x'])-float(rows[0]['com_x'])) for r in rows],label=name.replace('_',' '))
    ax.set(xlabel='Walking time (s)',ylabel='Forward centroid displacement (cm)',title='Measured forward progress; video camera follows the body')
    ax.grid(alpha=.2);ax.legend();fig.tight_layout();fig.savefig(out/'centroid_progress.png',dpi=170);plt.close(fig)
    lines=['FOOT-REMOVAL STUDY — FINAL COMPARISON','',
      'Bare means removing the four hinged foot assemblies, not adding a rounded cap or ball joint.',
      'Both models include identical CAD shank collision. Bare model mass:2.471719kg; hinged:2.534465kg.',
      'Nominal mass includes the estimated350g canopy. Arm pose is logicalzero, not the unverified real arm posture.',
      'Convex lower-leg collision closes fork gaps. Friction and6V actuator behavior are assumptions, not measurements.',
      'Search used seeded random sampling and hill climbing; no real robot commands were issued.',
      'Videos show one cycle with a camera following the body. Centroid plots show forward progress; four-cycle traces determine speed.',
      'Final comparisons cover4cycles at0.5ms timestep. Simulation qualification is not hardware validation.','']
    for n in names:
        r=by[n];m=r['metrics'];lines.append(f"{n}: {100*m['speed_m_s']:.3f}cm/s; minroll {m['roll_min_deg']:.2f}deg; utilization {m['torque_utilization_peak']:.3f}; tracking {m['tracking_peak_deg']:.2f}deg; qualified={r['qualified']}")
    lines.extend(['','Selected nominal label: '+str(complete.get('selected_label')),
      'Fast candidate friction holdouts passed: '+str(complete.get('fast_friction_holdouts_passed')),
      'Same-gait/same-friction pairs isolate geometry. Pad cases and separately retuned gaits change additional variables.',
      'Depth-based RL swing attribution is confounded by intentional depth sway. Use planned-phase or actual-unloaded sidecar readings (50Hz), not inherited depth-mask metrics.',
      'Contact-motion/slip proxy includes rolling; it is not a measured grip-loss distance.',
      'Interrupted render runs are archived as incomplete; final_v1 contains the completed physics continuation.'])
    audit=root/'rl_swing_phase_audit.json'
    if audit.exists():
        lines.extend(['', 'REAR-LEFT LOAD AUDIT (50Hz samples; unloaded means less than 1N):'])
        for trial in json.loads(audit.read_text(encoding='utf-8'))['trials']:
            if 'final_v1/comparison/' not in trial['trial']:continue
            unloaded=trial['masks']['actual_rl_unloaded']
            lines.append(f"{Path(trial['trial']).name}: minimum roll while RL unloaded {unloaded['roll_min_deg']:.2f}deg; another leg also below 1N during {100*unloaded['any_other_below_1N_fraction']:.1f}% of RL-unloaded samples.")
    lines.extend(['', 'DECISION:',
      'Removing the hinge eliminates its toe-folding mechanism, but does not eliminate body lean or contact instability.',
      'The fastest bare candidate passes nominal limits but fails the 15% torque-reserve requirement at friction coefficient 0.8.',
      'The lower-lean candidate reduces roll but spends more RL-unloaded time with another lightly loaded leg. It is not an unqualified stability improvement.',
      'These results do not establish that bare legs will work reliably on the physical robot. No gait was deployed.'])
    (out/'SLIDE_NOTES.txt').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    if (root/'run_v2/model_comparison.png').exists():shutil.copy2(root/'run_v2/model_comparison.png',out/'model_comparison.png')
    audit=root/'rl_swing_phase_audit.json'
    if audit.exists():shutil.copy2(audit,out/audit.name)
    for milestone in ('Milestone 9','Milestone 10'):
        dest=ROOT/milestone/'bare_leg_research';dest.mkdir(parents=True,exist_ok=True)
        for name in ('SLIDE_NOTES.txt','comparison.png','learning_curves.png','signed_roll_comparison.png','centroid_progress.png','model_comparison.png','rl_swing_phase_audit.json','complete.json','comparisons.json','manifest.json'):
            if (out/name).exists():shutil.copy2(out/name,dest/name)
        for path in (root/'videos').rglob('*'):
            if path.is_file() and path.suffix in ('.png','.mp4','.json'):
                target=dest/'videos'/path.relative_to(root/'videos');target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(path,target)
    return {'cases':len(by),'selected':complete.get('selected_label')}


if __name__=='__main__':
    print(build_final(sys.argv[1] if len(sys.argv)>1 else ROOT/'artifacts/bare_leg_research/final_v1'))



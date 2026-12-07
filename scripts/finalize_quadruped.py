"""Select sustained qualifiers and produce passive-foot evidence without UI."""
import json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts.run_quadruped_study import qualifies,write
from me193.sim.runner import run_trial
out=Path('artifacts/cad_quadruped_passive');candidates=[]
for file,field in ((out/'summary.json','verified'),(out/'refinement/summary.json','candidates')):
 data=json.loads(file.read_text())
 for c in data[field]:
  if all(qualifies(m) for m in c['metrics'].values()):candidates.append(c)
for label,source in [('early_random1',out/'optimization/random_1_00.json'),('fast09',out/'refinement/trial_09.json')]:
 metrics={str(t):json.loads((out/f'{label}_{t}s/metrics.json').read_text()) for t in (30,60)}
 if all(qualifies(m) for m in metrics.values()):candidates.append(dict(source=json.loads(source.read_text()),metrics=metrics))
if not candidates:raise RuntimeError('No optimized candidate passes sustained gates; baseline remains separate')
best=max(candidates,key=lambda c:c['metrics']['60']['phase_aligned_base_speed_m_s']);g=best['source']['gait'];f={x+'_foot':[.8,.005,.0001] for x in ('fl','fr','rl','rr')}
g['metadata'].update(ik_endpoint='foot_pin_center',passive_feet=True,pad_friction=f,contact_scenario='all_grippy',hardware_validated=False,selection='Fastest tested four-leg candidate passing30/60s gates; not globally optimal')
write(out/'finalist.json',g);write(out/'final_selection.json',dict(winner=best,qualified_candidates=len(candidates),qualification=dict(max_endpoint_yaw_deg=15,max_heading_deg=20,min_actual_joint_margin_rad=.02,max_lateral='max(.02m,.2forward)',positive_com_and_phase_base=True)))
print(json.dumps(best['metrics']['60']),flush=True)
m=run_trial(g,'models/cad_passive/robot.xml',duration=30,settle=5,pad_friction=f,record_dir=out/'finalist_video',video=True)
if not qualifies(m):raise RuntimeError('Video reproduction did not qualify')
import imageio.v2 as imageio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
r=imageio.get_reader(out/'finalist_video/gait.mp4');fig,ax=plt.subplots(2,3,figsize=(15,7))
for i,(a,sec) in enumerate(zip(ax.flat,[5,10,15,20,25,29])):
 im=r.get_data(sec*30);imageio.imwrite(out/f'frame_{i+1}.png',im);a.imshow(im);a.axis('off');a.set_title(f't={sec}s')
r.close();fig.tight_layout();fig.savefig(out/'frame_sequence.png',dpi=160);plt.close(fig)
rows=[]
for t,m in best['metrics'].items():rows.append(f"| {t}s | {m['speed_cm_s']:.4f} | {100*m['phase_aligned_base_speed_m_s']:.4f} | {m['final_heading_change_deg']:.3f} | {m['maximum_heading_error_deg']:.3f} | {m['lateral_displacement_m']:.4f} | {m['minimum_joint_limit_margin_rad']:.5f} |")
report='# Corrected passive-foot four-leg result\n\nModel: me193-cad-passive-v2; all eight leg motors cycle, both arm motors fixed. Four foot hinges are passive and unactuated. All-foot friction0.8 is exploratory and requires grippy rear pads. User confirmed pad edges are covered.\n\n| Trial | COM cm/s | Phase base cm/s | Final yaw deg | Max yaw deg | Lateral m | Min joint margin rad |\n|---|---:|---:|---:|---:|---:|---:|\n'+'\n'.join(rows)+'\n\nSpeed is whole-robot COM displacement over the measured interval after settling; phase-base speed is a separate complete-cycle metric. No falls and all stated directional/joint-margin gates pass. This is the fastest verified candidate in these bounded trials, not a global optimum or hardware speed claim. Pin-center IK does not control sole angle. Numerical passive hinge damping and contact coefficients remain unmeasured.\n\nReproduction, full gait, source parameters and exact metrics are in final_selection.json and finalist.json. The annotated30second movie is finalist_video/gait.mp4, with frame_sequence.png and individual frames. Random/hill/CEM curves cover equal3seedÃ—8evaluation budgets; local refinement24trials is separate and should not be combined into those equal-budget curves.\n'
(out/'FINAL_REPORT.md').write_text(report,encoding='utf8');print('Evidence ready',flush=True)

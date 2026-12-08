"""Select long-qualified v4 candidates, then optionally render the frozen winner."""
from pathlib import Path
import sys,json,copy
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.runner import run_trial
from scripts.run_lift_screen import qualifies
from scripts.run_quadruped_study import write

OUT=Path('artifacts/cad_lift_search/cad_filtered_optimizer')

def main():
 summary=json.loads((OUT/'summary.json').read_text());folder=OUT/'verification';folder.mkdir(exist_ok=True)
 existing=[]
 for path in folder.glob('*.json'):
  r=json.loads(path.read_text())
  if 'source'in r and 'metrics'in r and set(r['metrics'])=={'30','60'}:existing.append(r)
 candidates=[]
 for i,source in enumerate(summary['qualified_candidates'][:3]):
  match=next((r for r in existing if r['source']['gait']==source['gait']),None)
  if match is None:
   checks={};dirs={}
   for duration in (30,60):
    record=folder/f'final_candidate_{i}_{duration}s';dirs[str(duration)]=str(record)
    if(record/'metrics.json').exists():
     assert json.loads((record/'gait.json').read_text())==source['gait'];m=json.loads((record/'metrics.json').read_text())
    else:m=run_trial(source['gait'],'models/cad_clearance/robot.xml',duration=duration,settle=5,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,record_dir=record)
    checks[str(duration)]=m;print('Long qualification',i,duration,m['speed_cm_s'],qualifies(m),flush=True)
   match=dict(source=source,metrics=checks,evidence_directories=dirs,qualified=all(qualifies(m)for m in checks.values()))
   write(folder/f'final_candidate_{i}.json',match)
  candidates.append(match)
 # All already verified candidates remain eligible, including the screening fallback.
 candidates+=existing
 good=[r for r in candidates if all(qualifies(m)for m in r['metrics'].values())]
 if not good:raise RuntimeError('No long-qualified true-lift candidate')
 legwinner=max(good,key=lambda r:r['metrics']['60']['speed_m_s'])
 write(OUT/'optimizer_selection.json',dict(winner=legwinner));write(OUT/'optimizer_finalist.json',legwinner['source']['gait'])
 for pattern_path in sorted(OUT.glob('pattern_comparison*/summary.json')):
  pattern=json.loads(pattern_path.read_text())
  for candidate in pattern['verified']:
   if all(qualifies(m)for m in candidate['metrics'].values()):good.append(candidate);candidates.append(candidate)
  legwinner=max(good,key=lambda r:r['metrics']['60']['speed_m_s'])
 write(OUT/'leg_selection.json',dict(winner=legwinner))
 write(OUT/'leg_source.json',legwinner['source']);write(OUT/'leg_finalist.json',legwinner['source']['gait'])
 for arm_path in sorted(OUT.glob('arm_comparison*/comparison.json')):
  arm=json.loads(arm_path.read_text())
  if arm['extended']['source']['gait']==legwinner['source']['gait'] and arm.get('qualified') and arm.get('CAD_clearance_verified'):
   good.append(arm['tucked']);candidates.append(arm['tucked'])
 supplementary_path=OUT/'supplementary_candidate.json'
 if supplementary_path.exists():
  extra=json.loads(supplementary_path.read_text())
  if extra.get('full_CAD_clearance_verified') and all(qualifies(m)for m in extra['metrics'].values()):good.append(extra);candidates.append(extra)
 winner=max(good,key=lambda r:r['metrics']['60']['speed_m_s']);g=copy.deepcopy(winner['source']['gait'])
 selection=dict(winner=winner,target_slew_rad_s=5,initial_sole_clearance_m=.003,settle_s=5,ranking='Signed whole-robot COM speed at60s among30/60s qualifying candidates',qualification=dict(all_feet_lift=True,positive_com_and_phase_base=True,maximum_heading_deg=20,endpoint_heading_deg=15,lateral='max(.02m,.2forward)',minimum_active_joint_margin_rad=.02,feet_never_inverted=True,no_fall=True),full_assembly_CAD_review='See independent cad_validation evidence; qualification here is numeric simulation and measured CAD knee bounds, not a continuous swept-volume proof',candidates=candidates)
 write(OUT/'final_selection.json',selection);write(OUT/'finalist.json',g)
 write(OUT/'final_source.json',winner['source'])
 print('FROZEN',winner['metrics']['60']['speed_cm_s'],winner['evidence_directories'],flush=True)
 if '--selection-only'in sys.argv:return
 video=OUT/'finalist_video'
 if not(video/'gait.mp4').exists():m=run_trial(g,'models/cad_clearance/robot.xml',duration=30,settle=5,paddle_slew_rad_s=5,initial_sole_clearance_m=.003,record_dir=video,video=True)
 else:
  assert json.loads((video/'gait.json').read_text())==g;m=json.loads((video/'metrics.json').read_text())
 if not qualifies(m):raise RuntimeError('Video replay did not qualify')
 import imageio.v2 as imageio
 import matplotlib
 matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 reader=imageio.get_reader(video/'gait.mp4');fig,axes=plt.subplots(2,3,figsize=(15,7))
 for i,(ax,t)in enumerate(zip(axes.flat,(5,10,15,20,25,29))):
  image=reader.get_data(t*30);imageio.imwrite(OUT/f'frame_{i+1}.png',image);ax.imshow(image);ax.axis('off');ax.set_title(f't = {t} s')
 reader.close();fig.tight_layout();fig.savefig(OUT/'frame_sequence.png',dpi=170);plt.close(fig)
 source=winner['source'];attribution=(f"{source['optimizer_method']}, seed {source['optimizer_seed']}, exploratory evaluation {source['iteration']}"if'optimizer_method'in source else source.get('attribution','the separate family/posture screening stage'))
 progress=json.loads((OUT/'progress.json').read_text());metrics=winner['metrics'];report='# CAD-constrained, genuinely lifting four-leg gait\n\n'
 arm_pose=source['parameters'].get('arm_pose',{'arm_l':0,'arm_r':0})
 report+=f"The selected gait came from {attribution}. It uses model `me193-cad-clearance-v4`, the unchanged nominal 6 V motor envelope, all four grippy pads (assumed sliding coefficient 0.8), and a 5 rad/s target slew ceiling. All eight leg motors move; both arm targets remain fixed at {arm_pose} radians. Four feet remain passive.\n\n"
 report+='| Trial | COM speed (cm/s) | Phase-aligned base (cm/s) | Max heading (deg) | Actual joint margin (rad) | Lift cycles per foot |\n|---|---:|---:|---:|---:|---|\n'
 for duration,m in metrics.items():
  lifts=', '.join(f"{dict(fl='FL',fr='FR',rl='BL',rr='BR')[leg]}: {m['foot_lift']['legs'][leg]['complete_cycles_with_lift']}/{m['foot_lift']['complete_cycles']}"for leg in ('fl','fr','rl','rr'))
  report+=f"| {duration} s | {m['speed_cm_s']:.6f} | {100*m['phase_aligned_base_speed_m_s']:.6f} | {m['maximum_heading_error_deg']:.4f} | {m['minimum_joint_limit_margin_rad']:.6f} | {lifts} |\n"
 m=metrics['60'];report+=f"\nSpeed calculation: {m['forward_displacement_m']:.8f} m / {m['measured_interval_s']:.6f} s = {m['speed_m_s']:.9f} m/s = {m['speed_cm_s']:.6f} cm/s. Lateral displacement is {m['lateral_displacement_m']:.6f} m; final heading is {m['final_heading_change_deg']:.4f} degrees.\n\n"
 report+=f"The equal-budget optimizer comparison completed {progress['completed_physics_evaluations']} physics trials across random search, hill climbing and CEM, three seeds each. Invalid IK proposals are logged separately ({progress['invalid_proposals']}). Shared warm-start screening is excluded from those budgets. The two-panel curve separates warm-started incumbent performance from newly evaluated proposals. Exact method/seed attribution and held-out results are preserved in final_selection.json.\n\n"
 report+='The shared screen used 25 additional physics evaluations: one initial reference, twelve posture proposals and twelve family proposals. A predeclared late-improvement rule extended every optimizer run equally from twelve to twenty-four evaluations. The first twelve remain available as a separate comparison. Error bars show population standard deviation across three optimizer seeds, not physical uncertainty or confidence intervals.\n\n'
 stages=[('Manual hand-coded baseline',json.loads((OUT/'baseline_60s/metrics.json').read_text())['speed_cm_s']),('Equal-budget crawl optimization',json.loads((OUT/'optimizer_selection.json').read_text())['winner']['metrics']['60']['speed_cm_s']),('Separate trot CEM refinement',json.loads((OUT/'leg_selection.json').read_text())['winner']['metrics']['60']['speed_cm_s']),('Matched arm tuck',json.loads((OUT/'arm_comparison_trot/comparison.json').read_text())['tucked']['metrics']['60']['speed_cm_s']),('Final fastest qualified candidate',m['speed_cm_s'])]
 report+='| Separate stage | 60-second simulated COM speed (cm/s) |\n|---|---:|\n'+''.join(f'| {name} | {speed:.6f} |\n'for name,speed in stages)+'\n'
 report+='After the locked method comparison, paired crawl/trot tests used the same taller stance and three matched frequencies. The winning trot family received its own twelve-evaluation CEM refinement, seed 19367, with a separate learning curve. A matched arm-pose test then changed only the two fixed arm targets. Finally, the supplementary eight-evaluation hill-climber runs compared speed-only and energy/impact-weighted objectives; both selected the same later candidate. These stages are not mixed into the 216-evaluation error-bar plot.\n\n'
 straight=json.loads((OUT/'leg_selection.json').read_text())['winner']['metrics']['60'];report+=f"The extended-arm trot remains the straighter default: {straight['speed_cm_s']:.6f} cm/s with maximum heading error {straight['maximum_heading_error_deg']:.4f} degrees. The fastest tucked option has maximum heading error {m['maximum_heading_error_deg']:.4f} degrees. Both satisfy the predefined gates, but speed and straightness are separate considerations.\n\n"
 report+='Tucking did not improve every gait. On the earlier crawl, the matched tuck caused an actual front-left knee-limit violation and insufficient front-left lift, so it was rejected. The final trot permits the tuck. Its total mass is unchanged; at fixed phase zero, the tuck shifts whole-robot COM about 10.03 mm backward and 16.65 mm upward. Full inertia tensors and exact arm-entry/cycle intersection checks are retained in the comparison folders.\n\n'
 report+='Actual full-foot mesh clearance and ground forces establish the lifting claim: at least 2 mm clearance, under 0.1 N load, for at least 40 ms in at least 90% of complete cycles for every foot. The planned IK endpoint is the ankle pin; a planned lift alone would not establish this result. All-time sole orientation and active joint margins include settling.\n\n'
 report+='This is the fastest long-qualified candidate among the tested candidates, not a global optimum or a measured hardware speed. The model uses estimated mass, friction and actuator properties. Measured CAD knee constraints prevent the upper/lower interference discovered in earlier v3 trajectories; the independent full-assembly CAD review is sampled and must be reported with its sampling limits. Earlier v3 speeds are historical simulation diagnostics and cannot be treated as physically executable references.\n\n'
 report+='See STUDY_NOTES.md for algorithm details, manifest.json for bounds and source hashes, verification/ for complete 30/60 s traces, and the independent cad_validation directory for clearance and reproduction checks.\n'
 (OUT/'FINAL_REPORT.md').write_text(report,encoding='utf-8')
 print('Final video, frame sequence and report ready',flush=True)

if __name__=='__main__':main()

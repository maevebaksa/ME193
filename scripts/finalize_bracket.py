"""Select qualified v3 trials and produce annotated evidence headlessly."""
import sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.runner import run_trial
from scripts.run_quadruped_study import qualifies as old_qualifies,write
out=Path('artifacts/cad_quadruped_bracket')
def qualifies(m):return old_qualifies(m) and m['feet_never_inverted']
allc=[]
for folder,file,key in [(out,'search_summary.json','verified'),(out/'refinement','summary.json','candidates'),(Path('artifacts/cad_bracket_slew_search'),'summary.json','verified')]:
 for i,c in enumerate(json.loads((folder/file).read_text())[key]):
  c['evidence_directories']={str(t):str(folder/f'candidate_{i}_{t}s')for t in (30,60)}
  if all(qualifies(m)for m in c['metrics'].values()):allc.append(c)
upper=Path('artifacts/cad_bracket_slew_search/upper_cap/summary.json')
if upper.exists():
 for r in json.loads(upper.read_text())['trials']:
  if set(r['checks'])=={'30','60'} and all(qualifies(m)for m in r['checks'].values()):
   allc.append(dict(source=dict(gait=r['gait'],cap_rad_s=r['cap_rad_s'],parameters=json.loads(Path('artifacts/cad_bracket_slew_search/local_06.json').read_text())['parameters']),metrics=r['checks'],qualified=True,evidence_directories={str(t):str(upper.parent/f"cap_{r['cap_rad_s']}_{t}s")for t in (30,60)}))
w=max(allc,key=lambda c:c['metrics']['60']['phase_aligned_base_speed_m_s']);g=w['source']['gait'];cap=w['source'].get('cap_rad_s',1.);g['metadata'].update(target_slew_rad_s=cap,paddle_slew_rad_s=cap,ik_endpoint='foot_pin_center',passive_feet=True,all_four_legs_active=True,contact_scenario='all_grippy_estimated_mu_0.8',hardware_validated=False,selection='Fastest verified30/60second qualified trial in boundedv3searches, not a global optimum')
write(out/'finalist.json',g);write(out/'final_selection.json',dict(winner=w,qualified_verified_candidates=len(allc),target_slew_rad_s=cap,qualification=dict(positive_com_and_phase_base=True,endpoint_heading_deg=15,maximum_heading_deg=20,lateral_limit='max(.02m,.2forward)',actual_active_joint_margin_rad=.02,no_fall=True,feet_never_inverted=True)))
print('FINAL',w['metrics']['60']['speed_cm_s'],'cap',cap,w['evidence_directories'],flush=True)
if '--selection-only' in sys.argv:raise SystemExit(0)
folder=out/'finalist_video';m=run_trial(g,'models/cad_bracket/robot.xml',duration=30,settle=5,paddle_slew_rad_s=cap,record_dir=folder,video=True)
if not qualifies(m):raise RuntimeError('Video reproduction does not qualify')
import imageio.v2 as imageio
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
r=imageio.get_reader(folder/'gait.mp4');fig,axes=plt.subplots(2,3,figsize=(15,7))
for i,(ax,t)in enumerate(zip(axes.flat,[5,10,15,20,25,29])):
 im=r.get_data(t*30);imageio.imwrite(out/f'frame_{i+1}.png',im);ax.imshow(im);ax.axis('off');ax.set_title(f't={t}s')
r.close();fig.tight_layout();fig.savefig(out/'frame_sequence.png',dpi=160);plt.close(fig)
rows=[]
for t,m in w['metrics'].items():rows.append(f"| {t}s | {m['speed_cm_s']:.4f} | {100*m['phase_aligned_base_speed_m_s']:.4f} | {m['final_heading_change_deg']:.3f} | {m['maximum_heading_error_deg']:.3f} | {m['minimum_joint_limit_margin_rad']:.5f} |")
report='# Corrected bracket-limited four-leg propulsion\n\nModel me193-cad-bracket-v3: four gravity-stabilized feet, with actual STEP-derived bracket interference stops. Ten motors remain; no foot actuators or orientation controller. All soles start facing down and remain non-inverted throughout settling and motion.\n\n| Trial | COM cm/s | Cycle-aligned base cm/s | Final yaw deg | Maximum yaw deg | Active joint margin rad |\n|---|---:|---:|---:|---:|---:|\n'+'\n'.join(rows)+f'\n\nRequired target slew: {cap:g} rad/s. The6Vtorque-speed envelope is unchanged. All-foot sliding friction0.8 is an unmeasured assumption representing grippy front AND rear pads. The gait is not a slippery-rear recommendation.\n\n'
m=w['metrics']['60'];report+=f"Measured whole-robot COM forward displacement {m['forward_displacement_m']:.6f}m over {m['measured_interval_s']:.6f}s gives {m['speed_m_s']:.8f}m/s. Lateral displacement {m['lateral_displacement_m']:.6f}m remains within the stated direction gate.\n\n"
report+='This is four-leg crawl/propulsion with substantial loaded sliding, not a claim of full clearance walking. The planned IK endpoints are ankle pins, not freely rotating sole centroids. Actual contact loading is recorded at every physics step.\n\n| Foot | Fraction below0.1N ground load | Maximum sole tilt deg | Foot actuator torque Nm |\n|---|---:|---:|---:|\n'
for leg in ('fl','fr','rl','rr'):
 c=m['foot_contact'][leg];o=m['foot_orientation'][leg];report+=f"| {leg.upper()} | {100*c['unloaded_motion_steps']/c['motion_steps']:.3f}% | {o['maximum_sole_tilt_deg']:.3f} | {o['maximum_actuator_torque_Nm']:.6f} |\n"
report+='\nSearch evidence separates72equal-budget random/hill/CEM evaluations from12mechanistic screens,24local refinements and paired target-slew tests plus12timing refinements. Compact trot attempts moved backward and were rejected. Candidates violating actual active-joint margin were rejected even when faster. This is the fastest verified candidate tested, not a global optimum or measured hardware speed. Exact parameters and source directories are in final_selection.json.\n\nSee docs/cad-foot-stops.md and artifacts/cad_foot_clearance for exact collision scans and independent verification. Earlier v2 feet could flip because bracket interference was absent; its results are historical.\n'
(out/'FINAL_REPORT.md').write_text(report,encoding='utf8')
print('Final video/report ready',flush=True)

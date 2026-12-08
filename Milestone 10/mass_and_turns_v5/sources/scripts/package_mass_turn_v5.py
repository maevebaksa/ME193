"""Prepare v5 mass evidence; publish appendices only after finalized motion proof is defined."""
import argparse
from collections import defaultdict
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
MODEL=ROOT/'models/cad_mass_v5'
ASSETS=ROOT/'artifacts/cad_turn_v2/mass_figures'

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def dump(path,data):path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8')

def prepare_mass():
 import matplotlib
 matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 manifest=json.loads((MODEL/'manifest.json').read_text())
 estimates=json.loads((ROOT/'artifacts/mass_audit_2026_12_08/printed_mass_estimate.json').read_text())
 assert estimates['complete'] and manifest['model_id']=='me193-cad-mass-v5'
 ASSETS.mkdir(parents=True,exist_ok=True)
 categories=defaultdict(float)
 for c in manifest['components']:
  if c.get('included_robot',True):categories[c['mass_category']]+=c['mass_kg']
 labels={'pla':'22 PLA parts, including canopy','soft_gripper_tpe':'3 TPE fingers','lx16a':'10 LX-16A servo assemblies','battery':'1 battery (user estimate)',
  'raspberry_pi_4_model_b':'1 Raspberry Pi 4','adafruit_lsm6dsox_lis3mdl_4517':'1 Adafruit 4517 IMU',
  'yynmos_4':'1 MOSFET module','zk_jva_12kx':'1 DC converter','buslinker_v2_2':'1 BusLinker board',
  'diminus_dc6v_air_pump':'1 air pump','solenoid_0520f_6v':'1 solenoid valve'}
 rows=sorted(categories.items(),key=lambda x:x[1])
 fig,ax=plt.subplots(figsize=(10,6.5),layout='constrained')
 fig.get_layout_engine().set(rect=(0,.06,1,.94))
 bars=ax.barh([labels.get(k,k.replace('_',' ').title()) for k,v in rows],[v*1000 for k,v in rows],color='#377c92')
 ax.bar_label(bars,labels=[f'{v*1000:.1f} g' for k,v in rows],padding=4)
 ax.set_xlim(0,max(categories.values())*1200);ax.set_xlabel('Estimated assembly mass (g)')
 ax.set_title(f'v5 mass model: {manifest["total_mass_kg"]:.4f} kg total\n22 PLA parts; purchased assemblies counted once')
 fig.text(.5,.005,'Canopy anchored to user estimate ≈350 g; missing small hardware excluded from nominal.',ha='center',fontsize=9)
 fig.savefig(ASSETS/'mass_breakdown_v5.png',dpi=170);plt.close(fig)
 variants=json.loads((ROOT/'artifacts/cad_turn_v2/variants/summary.json').read_text())
 selected=['canopy_300g','canopy_500g','printed_orientation_heavy','added_hardware_150g','combined_heavy','payload_46g']
 scenario=[('Nominal v5',manifest['total_mass_kg'])]+[(r['name'].replace('_',' '),r['mass_kg']) for r in variants['cases'] if r['name'] in selected]
 fig,ax=plt.subplots(figsize=(10,5.8),layout='constrained')
 fig.get_layout_engine().set(rect=(0,.06,1,.94))
 bars=ax.barh([x[0] for x in scenario],[x[1] for x in scenario],color=['#377c92']+['#8799ad']*(len(scenario)-1));ax.invert_yaxis()
 ax.bar_label(bars,fmt='%.4f kg',padding=4);ax.set_xlim(0,3.3);ax.set_xlabel('Total robot mass (kg)')
 ax.set_title('Engineering mass scenarios — not measured confidence bounds')
 fig.text(.5,.005,'Canopy 300–500 g; orientation choices unknown; added hardware and payload are hypothetical.',ha='center',fontsize=9)
 fig.savefig(ASSETS/'mass_scenarios_v5.png',dpi=170);plt.close(fig)
 # Extract new inertial XML, never reuse old-model link snippets.
 tree=ET.parse(MODEL/'robot.urdf');slides=ASSETS/'urdf_slides';slides.mkdir(exist_ok=True)
 snippets=[]
 for kind in ('link','joint'):
  for item in tree.getroot().findall(kind):
   stem=f'{kind}_{item.attrib["name"]}';xmlpath=slides/(stem+'.xml')
   xmlpath.write_text(ET.tostring(item,encoding='unicode')+'\n',encoding='utf-8')
   picture=ROOT/'artifacts/cad_clearance_inspection/slide_assets'/(stem+'.png')
   if not picture.exists():raise FileNotFoundError(picture)
   shutil.copy2(picture,slides/picture.name)
   snippets.append({'name':item.attrib['name'],'kind':kind,'xml':xmlpath.relative_to(ASSETS).as_posix(),'highlight_source':picture.relative_to(ROOT).as_posix(),'highlight_source_sha256':sha(picture)})
 assert len(snippets)==29
 geometry_note='Highlights reuse v4 geometry only: mesh vertices, link ownership and joint axes are unchanged. All XML excerpts are freshly extracted from the v5 URDF, including new mass/COM/inertias.'
 (slides/'README.md').write_text('# v5 URDF excerpts\n\n'+geometry_note+'\n\n15 links + 14 joints = 29 excerpts and corresponding highlights.\n',encoding='utf-8')
 sources=[MODEL/'robot.xml',MODEL/'robot.urdf',MODEL/'profile.json',MODEL/'manifest.json',MODEL/'provenance.json',ROOT/'artifacts/mass_audit_2026_12_08/printed_mass_estimate.json',ROOT/'artifacts/cad_turn_v2/variants/summary.json',Path(__file__)]
 summary={'model_id':manifest['model_id'],'mass_kg':manifest['total_mass_kg'],'categories_kg':dict(categories),'scenarios':scenario,'canopy_anchor_kg':.35,'canopy_engineering_range_kg':[.3,.5],'highlights_note':geometry_note,'snippets':snippets,'sources':{p.relative_to(ROOT).as_posix():sha(p) for p in sources}}
 dump(ASSETS/'mass_evidence.json',summary)
 print(json.dumps({'mass_assets_prepared':True,'snippets':len(snippets),'model_id':manifest['model_id'],'milestone_folders_changed':False}))

def package():
 selection=ROOT/'artifacts/cad_turn_v2/final_selection.json'
 if not selection.exists():raise ValueError('Final turn selection is missing; mass preparation only is available')
 data=json.loads(selection.read_text())
 if data.get('finalized') is not True:raise ValueError('Final turn selection must explicitly be finalized')
 validate_selection(data)
 for number in (9,10):
  if (ROOT/f'Milestone {number}'/'mass_and_turns_v5').exists():raise ValueError('Preserve existing appendix; explicitly archive it before rebuilding')
 prepare_mass()
 report=ROOT/'artifacts/cad_turn_v2/assignment_report';report.mkdir(exist_ok=True)
 make_comparisons(data,report)
 for number in (9,10):
  parent=ROOT/f'Milestone {number}';destination=parent/'mass_and_turns_v5'
  if destination.exists():raise ValueError('Preserve existing appendix; explicitly archive it before rebuilding')
  old=parent/'corrected_passive_feet'
  protected={p:sha(p) for p in old.rglob('*') if p.is_file()}
  # All model/source and destination paths are checked before any tree copy.
  if not destination.resolve().is_relative_to(ROOT):raise ValueError('Unsafe destination')
  destination.mkdir();records=[]
  def copy_file(source,relative):
   source=source.resolve();target=(destination/relative).resolve()
   if not source.is_relative_to(ROOT) or not target.is_relative_to(destination):raise ValueError('Unsafe evidence path')
   target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,target)
   records.append({'path':target.relative_to(destination).as_posix(),'source':source.relative_to(ROOT).as_posix(),'source_sha256':sha(source),'sha256':sha(target),'bytes':target.stat().st_size})
  def copy_tree(source,relative,extensions=None):
   for p in sorted(source.rglob('*')):
    if p.is_file() and (extensions is None or p.suffix.lower() in extensions):copy_file(p,Path(relative)/p.relative_to(source))
  copy_tree(MODEL,'model')
  copy_tree(ASSETS,'mass')
  copy_tree(report,'report')
  copy_file(selection,'final_selection.json')
  audit_path=ROOT/'artifacts/cad_turn_v2/independent_optimizer_audit.json'
  if audit_path.exists():copy_file(audit_path,'independent_optimizer_audit.json')
  copy_file(ROOT/'scripts/audit_turning_v2.py','sources/scripts/audit_turning_v2.py')
  for name in ('mass-audit-2026-12-08.md','component-mass-sources.md','turn-sensitivity-models.md','turn-stability-audit.md','turning-v2-study.md'):
   copy_file(ROOT/'docs'/name,Path('docs')/name)
  copy_tree(ROOT/'artifacts/mass_audit_2026_12_08','mass_audit',{'.json','.py','.md'})
  for name in ('package_mass_turn_v5.py','build_turn_variants.py','build_turn_pd_variants.py','build_mass_model.py'):
   copy_file(ROOT/'scripts'/name,Path('sources/scripts')/name)
  trial_extensions={'.json','.csv','.png','.mp4','.md','.txt','.py'}
  for label,path in data['matched_baselines'].items():copy_tree(repository_path(path),Path('matched_baselines')/label,trial_extensions)
  for label,path in data.get('forward_videos',{}).items():copy_tree(repository_path(path),Path('forward_videos')/label,trial_extensions)
  support=ROOT/'artifacts/cad_turn_v2/support_analysis'
  if support.exists():copy_tree(support,'support_analysis',trial_extensions)
  demand=ROOT/'artifacts/cad_turn_v2/demand_analysis'
  if demand.exists():copy_tree(demand,'demand_analysis',trial_extensions)
  skew=ROOT/'artifacts/cad_turn_v2/serial_skew'
  if skew.exists():copy_tree(skew,'serial_skew',trial_extensions)
  phase_push=ROOT/'artifacts/cad_turn_v2/phase_push_checks'
  if phase_push.exists():copy_tree(phase_push,'phase_push_checks',trial_extensions)
  baseline_sensitivity=ROOT/'artifacts/cad_turn_v2/baseline_robustness'
  if baseline_sensitivity.exists():copy_tree(baseline_sensitivity,'baseline_sensitivity',trial_extensions)
  candidates=[(Path('turns')/direction,winner) for direction,winner in data['winners'].items()]
  candidates += [(Path('turn_alternatives')/label,record) for label,record in data.get('turn_alternatives',{}).items()]
  for location,winner in candidates:
   copy_file(repository_path(winner['gait']),location/'gait.json')
   for key in ('nominal60','video'):copy_tree(repository_path(winner[key]),location/key,trial_extensions)
   copy_file(repository_path(winner['cad_audit']),location/'cad_audit.json')
   robustness=repository_path(winner['robustness'])
   copy_tree(robustness.parent,location/'robustness',trial_extensions)
  # Preserve relative mesh references of scenario models in a mirrored subtree.
  scenario_models={}
  for _,winner in candidates:
   manifest=json.loads((repository_path(winner['robustness']).parent/'manifest.json').read_text())
   for batch in manifest['batches']:
    for case in batch['manifest']['cases']:
     if case['name'] in scenario_models and scenario_models[case['name']]!=case['model']:raise ValueError('Scenario model identity differs across selections')
     scenario_models[case['name']]=case['model']
  for model_path in sorted(set(scenario_models.values())|{'models/cad_mass_v5'}):
   copy_tree(repository_path(model_path),Path('repository_models')/model_path)
  portable=dict(model_id=data['model_id'],model_dir='model',repository_provenance='final_selection.json',
   matched_baselines={label:'matched_baselines/'+label for label in data['matched_baselines']},
   forward_videos={label:'forward_videos/'+label for label in data.get('forward_videos',{})},
   scenario_models={label:'repository_models/'+path for label,path in scenario_models.items()},turns={})
  for location,winner in candidates:
   portable['turns'][location.as_posix()]=dict(gait=(location/'gait.json').as_posix(),nominal60=(location/'nominal60').as_posix(),
    video=(location/'video').as_posix(),cad_audit=(location/'cad_audit.json').as_posix(),robustness=(location/'robustness/summary.json').as_posix(),
    robustness_failed_cases=winner['robustness_failed_cases'])
  dump(destination/'portable_selection.json',portable)
  records.append({'path':'portable_selection.json','source':'Generated local-path index; original repository provenance retained separately',
   'sha256':sha(destination/'portable_selection.json'),'bytes':(destination/'portable_selection.json').stat().st_size})
  for index,path in enumerate(data['studies']):
   study=repository_path(path)
   for p in study.rglob('*'):
    # Retain histories/manifests, source snapshots and summary figures, not every failed trial movie.
    if p.is_file() and (p.name in {'manifest.json','history.json','histories.json','summary.json','progress.json','complete.json','learning_curves.png','learning_curve.png','README.md'} or 'sources' in p.relative_to(study).parts):
     copy_file(p,Path('studies')/f'study_{index+1}'/p.relative_to(study))
  shared_studies=ROOT/'artifacts/cad_turn_v2/studies'
  for p in shared_studies.iterdir():
   if p.is_file() and p.suffix.lower() in {'.png','.json','.md'}:copy_file(p,Path('studies')/p.name)
  guide=slide_guide(number,data)
  generated={'START_HERE.md':guide,'SLIDE_BY_SLIDE.md':guide}
  for name,content in generated.items():
   p=destination/name;p.write_text(content,encoding='utf-8');records.append({'path':name,'source':'Generated by scripts/package_mass_turn_v5.py','sha256':sha(p),'bytes':p.stat().st_size})
  dump(destination/'source_manifest.json',{'model_id':data['model_id'],'finalized':True,'selection_source_sha256':sha(selection),'files':records})
  for row in records:
   if sha(destination/row['path'])!=row['sha256']:raise ValueError('Packaged hash mismatch')
  assert protected=={p:sha(p) for p in protected},'Previous v4 evidence changed'
  start=parent/'START_HERE.md';text=start.read_text(encoding='utf-8')
  marker='## New v5 mass and turning appendix'
  if marker not in text:
   start.write_text(marker+'\n\nUse [mass_and_turns_v5/START_HERE.md](mass_and_turns_v5/START_HERE.md) for the revised mass model and matched turning evidence. Existing corrected_passive_feet results retain their original v4 mass assumptions and are not v5 performance claims.\n\n'+text,encoding='utf-8')
  root_manifest=json.loads((parent/'source_manifest.json').read_text())
  root_manifest['v5_appendix_manifest']='mass_and_turns_v5/source_manifest.json'
  root_manifest['files']=[{'path':p.relative_to(parent).as_posix(),'sha256':sha(p)} for p in sorted(parent.rglob('*')) if p.is_file() and p!=parent/'source_manifest.json']
  dump(parent/'source_manifest.json',root_manifest)
  print(json.dumps({'milestone':number,'appendix_files':len(records),'previous_v4_files_unchanged':len(protected)}))

def observations(folder,direction=None):
 m=json.loads((folder/'metrics.json').read_text())
 sign=1 if direction=='left' else -1
 return {'yaw_deg_s':sign*m['unwrapped_heading_change_deg']/m['measured_interval_s'] if direction else None,
  'speed_cm_s':m['speed_m_s']*100,'excursion_m':m['stability']['max_com_excursion_m'],
  'tilt_deg':m['maximum_body_tilt_deg'],'margin_rad':m['minimum_joint_limit_margin_rad'],
  'lift':m['foot_lift']['all_feet_lift'],'nonfoot_contact_steps':m['stability']['nonfoot_ground_contact_steps'],
  'interval_s':m['measured_interval_s']}

def make_comparisons(data,out):
 import matplotlib
 matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 rows=[]
 for label,path in data['matched_baselines'].items():
  direction='left' if label.startswith('left') else 'right' if label.startswith('right') else None
  rows.append(dict(label='baseline '+label,kind='baseline',**observations(repository_path(path),direction)))
 for direction,winner in data['winners'].items():rows.append(dict(label='selected '+direction,kind='selected',**observations(repository_path(winner['nominal60']),direction)))
 for label,record in data.get('turn_alternatives',{}).items():rows.append(dict(label='alternative '+label,kind='alternative',**observations(repository_path(record['nominal60']),record['direction'])))
 fig,axes=plt.subplots(2,2,figsize=(14,10),layout='constrained')
 for ax,key,title in zip(axes.flat,('yaw_deg_s','speed_cm_s','excursion_m','tilt_deg'),('Signed requested yaw (deg/s)','Signed world-forward COM speed (cm/s)','Maximum COM excursion (m)','Maximum body tilt (deg)')):
  subset=[r for r in rows if r['yaw_deg_s'] is not None] if key in ('yaw_deg_s','excursion_m') else rows
  bars=ax.barh([r['label'] for r in subset],[r[key] for r in subset],color=['#377c92' if r['kind']=='selected' else '#8799ad' for r in subset]);ax.bar_label(bars,fmt='%.3f',padding=3);ax.margins(x=.18);ax.set_title(title);ax.invert_yaxis()
 fig.suptitle('Matched v5 60 s trials; yaw and excursion panels show turns only')
 fig.savefig(out/'matched_comparison.png',dpi=160);plt.close(fig)
 robust=[]
 robustness_records=list(data['winners'].items())+[(label,record) for label,record in data.get('turn_alternatives',{}).items()]
 for direction,winner in robustness_records:
  summary=json.loads(repository_path(winner['robustness']).read_text())
  for case in summary['cases']:robust.append(dict(direction=direction,**case))
 if robust:
  selections=list(dict.fromkeys(r['direction'] for r in robust))
  focus=('nominal','combined_heavy','added_hardware_150g','contact_solref_004_dt001','supply_sag','servo_pd_half')
  labels={'nominal':'Nominal','combined_heavy':'Combined heavy','added_hardware_150g':'+150 g hardware','contact_solref_004_dt001':'Stiffer contact / 1 ms','supply_sag':'Supply sag','servo_pd_half':'Half servo PD'}
  def bar_panel(ax,subset,key,title,short=False):
   bars=ax.barh([labels.get(r['case'],r['case']) if short else r['case'] for r in subset],[r[key] for r in subset],color=['#377c92' if r['valid'] else '#b75a56' for r in subset])
   ax.bar_label(bars,fmt='%.3f',padding=3,fontsize=8);ax.margins(x=.2);ax.set_title(title);ax.invert_yaxis();ax.tick_params(axis='y',labelsize=9)
  fig,axes=plt.subplots(2,len(selections),figsize=(5.2*len(selections),8),squeeze=False,layout='constrained')
  for column,selection in enumerate(selections):
   subset=sorted([r for r in robust if r['direction']==selection and r['case'] in focus],key=lambda r:focus.index(r['case']))
   for row,(key,title) in enumerate((('signed_yaw_rate_deg_s','Yaw deg/s'),('max_com_excursion_m','Max excursion m'))):bar_panel(axes[row,column],subset,key,selection+' / '+title,True)
  fig.suptitle('Selected engineering scenarios: blue passes, red fails; missing scenarios are not invented')
  fig.savefig(out/'robustness_comparison.png',dpi=160);plt.close(fig)
  for selection in selections:
   subset=[r for r in robust if r['direction']==selection];half=math.ceil(len(subset)/2)
   fig,axes=plt.subplots(2,2,figsize=(16,9),layout='constrained')
   for row,chunk in enumerate((subset[:half],subset[half:])):
    for column,(key,title) in enumerate((('signed_yaw_rate_deg_s','Yaw deg/s'),('max_com_excursion_m','Max excursion m'))):bar_panel(axes[row,column],chunk,key,title)
   fig.suptitle(selection+' — all recorded sensitivity cases; blue passes / red fails')
   safe=''.join(c if c.isalnum() or c in '_-' else '_' for c in selection)
   fig.savefig(out/('robustness_full_'+safe+'.png'),dpi=160);plt.close(fig)
 dump(out/'comparison_data.json',{'matched_trials':rows,'robustness':robust})
 lines=['# Matched v5 measurements','','All values below are read from trial metrics. Existing v4 results use a different mass distribution.','','| Trial | Signed yaw deg/s | COM cm/s | Max excursion m | Max tilt deg | Joint margin rad | All-foot lift | Nonfoot contact steps |','|---|---:|---:|---:|---:|---:|---|---:|']
 for r in rows:lines.append(f"| {r['label']} | {r['yaw_deg_s'] if r['yaw_deg_s'] is not None else 'N/A'} | {r['speed_cm_s']:.4f} | {r['excursion_m']:.4f} | {r['tilt_deg']:.3f} | {r['margin_rad']:.4f} | {r['lift']} | {r['nonfoot_contact_steps']} |")
 lines+=['','## Scenario failures remain part of the evidence','']
 for label,record in robustness_records:
  failed=record['robustness_failed_cases']
  lines.append(f"- {label}: {24-len(failed)}/24 scenarios pass; failed: {', '.join(failed) if failed else 'none'}.")
 lines+=['','Sensitivity scenarios are assumptions, not measured tolerances. A passing tilt gate alone does not establish support stability. Read support traces and nonfoot contact counts.','','## Limitations','']+['- '+s for s in data.get('limitations',[])]
 (out/'REPORT.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')

def slide_guide(number,data):
 records=list(data['winners'].items())+list(data.get('turn_alternatives',{}).items())
 robustness_summary='\n'.join(f"- {label}: {24-len(record['robustness_failed_cases'])}/24 scenarios pass; failed: {', '.join(record['robustness_failed_cases']) if record['robustness_failed_cases'] else 'none'}." for label,record in records)
 videos=[(label.replace('_',' ').title(),f'forward_videos/{label}') for label in data.get('forward_videos',{})]
 videos += [(direction.title()+' turn',f'turns/{direction}/video') for direction in data['winners']]
 videos += [(label.replace('_',' ').title(),f'turn_alternatives/{label}/video') for label in data.get('turn_alternatives',{})]
 quick='| Motion | Movie | Frames | Motor plots |\n|---|---|---|---|\n'
 quick+='\n'.join(f'| {label} | [MP4]({path}/gait.mp4) | [Sequence]({path}/frame_sequence.png) | [Angles/speed/torque]({path}/motor_telemetry.png) |' for label,path in videos)
 return f'''# Milestone {number}: v5 mass and turning appendix

Use this appendix for model **me193-cad-mass-v5**. Nominal mass is 2.534465 kg; canopy approximately 350 g is a user estimate, not a scale measurement. The earlier `corrected_passive_feet` folder remains unchanged and describes v4 mass assumptions.

## Open the presentation assets

{quick}

The refreshed forward movies use unchanged gait commands on the new mass model. Use the fast forward video for the fastest forward-motion demonstration; compare the straighter option separately. A turn's world-forward COM speed is not its yaw rate.

## Build the slides

1. **Model and mass** — use `mass/mass_breakdown_v5.png`, `mass/mass_scenarios_v5.png` and the source audit in `docs/`. Explain known electronics quantities and unmeasured small hardware.
2. **Matched turning comparison** — use `report/matched_comparison.png` and `report/REPORT.md`. Compare each selected direction against its declared matched baseline. An absent selected direction means no accepted improvement, not a missing success.
3. **Learning process** — use study histories and learning curves in `studies/`. State the exact recorded seeds, budgets and stage ordering from manifests. Do not combine post-hoc validation or sensitivity trials into optimizer counts or invent error bars.
4. **Motion evidence** — `turns/<direction>/video/` contains actual movies and any rendered frames/motor/centroid plots; `nominal60/` contains sustained verification. Report yaw in deg/s and COM speed in both m/s and cm/s. These research trajectories are not calibrated hardware turn-angle commands.
5. **Support and robustness** — show `report/robustness_comparison.png` when available and actual support figures/traces alongside body tilt. Red bars are failures. Nonfoot support, lift, contact and excursion are separate checks; no blanket hardware robustness claim follows.
6. **Full URDF appendix** — `model/robot.urdf` plus all 29 `mass/urdf_slides/` snippets and highlights (15 links, 14 joints). New v5 inertias are in the XML. The reused highlights show unchanged geometry only.

Nominally qualified alternatives in `turn_alternatives/` are checked against their own declared matched baseline, just like the selected turns. Nominal qualification does not mean every engineering scenario passed:

{robustness_summary}

Compare yaw rate and maximum excursion together; a faster turn can require more space. `demand_analysis/` provides sampled torque/speed/power when available; neither servo heat nor continuous-duty capability is validated. `serial_skew/` contains available sequential bus-timing sensitivity evidence, which is distinct from synchronized nominal simulations.

The compact robustness overview shows nominal, combined-heavy, added-hardware, stiffer-contact/1 ms, supply-sag and half-PD cases where measured. Use `report/robustness_full_<selection>.png` for each selection's complete landscape table of bars, and `report/comparison_data.json` for exact values and gate results. Turn-only yaw/excursion panels exclude long forward translations so drift differences remain readable.

When present, `phase_push_checks/` retains separate worst-support-phase push trials. These are additional checks, not extra cases in the fixed 24-scenario comparison and not optimizer iterations. Read each batch manifest for its exact gait and force timing; exploratory candidates may differ from the finalized selection.

`baseline_sensitivity/` contains explicitly tested subsets for the previous commands under the same changed assumptions. These subsets are not complete 24-case matrices; use matching case names and trial durations when comparing them with the new turns.

## Rubric mapping (assign final slide numbers after arranging your PowerPoint)

| Exact rubric wording | Points | Suggested appendix pages | Evidence / limits |
|---|---:|---|---|
| Mass/inertia properties included in URDF | 10 | V1 and V6–V34 | Full v5 model and per-link inertia excerpts |
| Contact/collision included in URDF | 10 | V6–V34 | Model collision geometry; sensitivity is separate |
| Joint limits included in URDF | 10 | V6–V34 | Active and passive joint excerpts |
| Other goals tried (e.g. jumping, turning) | 10 | V2–V5 | Actual turning attempts and accepted winners; simulation only |
| robot moving (frames + link to video) | 10 | V4 | Supplied actual movies/frames, if accepted winners exist |
| plots of motor speed/position/torques | 10 | V4 | Actual recorded motor plots and telemetry |
| Plotted motor angles/speed/torque as function of time. | 10 | V4 | Milestone 9 wording for the same evidence; do not double-count |
| Learning curve error bars show from multiple runs | 10 | V3 | Claim only where actual multi-seed histories support the displayed error bars |

This appendix does not supply personal title-page data, physical photos, discussion-board posts or portfolio links. No credit is claimed for those missing items. Review the original assignment's exact capitalization and rubric list when assembling the final deck.

## Sources

[Selection and provenance](final_selection.json), [mass audit](docs/mass-audit-2026-12-08.md), [component sources](docs/component-mass-sources.md), [sensitivity assumptions](docs/turn-sensitivity-models.md), [measurement report](report/REPORT.md), and [file hashes](source_manifest.json).

[Portable local-path index](portable_selection.json) locates the copied evidence without the original checkout. Original JSON proof records retain their repository-relative provenance paths. Scenario XML/profile files are preserved under `repository_models/` with the original relative mesh-directory layout, so their physical inputs remain available rather than only their numeric results.
'''

def repository_path(value):
 path=(ROOT/value).resolve()
 if not path.is_relative_to(ROOT) or not path.exists():raise ValueError('Missing or external evidence path: '+str(value))
 return path

EXPECTED_SCENARIOS=set(('nominal combined_heavy contact_solref_004_dt001 supply_sag canopy_300g canopy_500g printed_orientation_heavy added_hardware_150g foot_friction_05 foot_friction_11 contact_condim4 contact_condim6 timestep_001 pin_damping_quarter pin_damping_fourfold pin_friction_005 payload_46g contact_solref_004_dt002 push_x_-1 push_x_+1 push_y_-1 push_y_+1 servo_pd_half servo_pd_double').split())


def checked_gait(path,expected=None,digest=None):
 if digest is not None and sha(path)!=digest:raise ValueError('Gait source hash mismatch')
 gait=json.loads(path.read_text(encoding='utf-8'))
 if expected is not None and gait!=expected:raise ValueError('Proof used different gait commands')
 return gait


def validate_trial(folder,model=MODEL,expected_gait=None,duration=None):
 model=Path(model);profile=json.loads((model/'profile.json').read_text())
 m=json.loads((folder/'metrics.json').read_text());gait=checked_gait(folder/'gait.json',expected_gait)
 if m.get('model_id')!=profile['model_id'] or gait.get('model_id')!=profile['model_id']:raise ValueError('Trial used different mass model')
 if m.get('profile_sha256')!=sha(model/'profile.json'):raise ValueError('Trial profile hash mismatch or missing')
 xml=(model/'robot.xml').read_text()
 if m.get('model_sha256')!=hashlib.sha256(xml.encode()).hexdigest():raise ValueError('Trial model XML hash mismatch or missing')
 tree=ET.fromstring(xml);compiler=tree.find('compiler');assets={}
 for kind in ('mesh','texture','hfield'):
  directory=compiler.get(kind+'dir','') if compiler is not None else ''
  for asset in tree.findall('asset/'+kind):
   if asset.get('file'):
    source=(model/directory/asset.get('file')).resolve()
    if not source.is_relative_to(ROOT.resolve()):raise ValueError('External repository model asset')
    assets[Path(os.path.relpath(source,model)).as_posix()]=sha(source)
 recorded={k.replace('\\','/'):v for k,v in m.get('asset_sha256',{}).items()}
 if recorded!=assets or not assets:raise ValueError('Trial geometry asset hashes differ or missing')
 for key,value in [('target_control_interval_s',.02),('paddle_slew_rad_s',5.),('settle_s',5.),('initial_sole_clearance_m',.003)]:
  if m.get(key)!=value:raise ValueError('Trial protocol mismatch: '+key)
 if duration is not None and not math.isclose(m.get('duration_s',0),duration,abs_tol=1e-9):raise ValueError('Trial duration mismatch')
 if not math.isfinite(m.get('measured_interval_s',float('nan'))) or m['measured_interval_s']<m['duration_s']-5.01:raise ValueError('Trial measurement interval incomplete')
 if not math.isclose(m['stability']['robot_mass_kg'],profile['total_mass_kg'],abs_tol=1e-9):raise ValueError('Trial mass differs from model profile')
 return m


def validate_robustness(winner,direction,expected_gait):
 import sys
 if str(ROOT) not in sys.path:sys.path.insert(0,str(ROOT))
 from scripts.optimize_turning_v2 import assess
 path=repository_path(winner['robustness']);summary=json.loads(path.read_text());manifest=json.loads((path.parent/'manifest.json').read_text())
 if summary.get('complete') is not True:raise ValueError('Robustness study incomplete')
 rows=summary.get('cases',[])
 if len(rows)!=24 or {r['case'] for r in rows}!=EXPECTED_SCENARIOS:raise ValueError('Robustness scenario coverage must be exactly24 distinct cases')
 if manifest.get('direction')!=direction:raise ValueError('Robustness direction mismatch')
 for key,value in [('duration_s',30),('settle_s',5),('control_interval_s',.02),('max_excursion_m',.15)]:
  if manifest.get(key)!=value:raise ValueError('Robustness protocol mismatch: '+key)
 definitions={}
 batches=manifest.get('batches')
 if not isinstance(batches,list) or not batches:raise ValueError('Combined robustness batch provenance missing')
 for batch in batches:
  original=repository_path(batch['summary'])
  if sha(original)!=batch['sha256']:raise ValueError('Robustness batch summary hash mismatch')
  b=batch['manifest']
  if json.loads((original.parent/'manifest.json').read_text())!=b:raise ValueError('Robustness batch manifest mismatch')
  checked_gait(repository_path(b['gait_source']),expected_gait,b['gait_sha256'])
  if b['gait_sha256']!=manifest['gait_sha256']:raise ValueError('Robustness command source mismatch')
  for case in b['cases']:
   if case['name'] in definitions and definitions[case['name']]!=case:raise ValueError('Conflicting robustness case definitions')
   definitions[case['name']]=case
 if set(definitions)!=EXPECTED_SCENARIOS:raise ValueError('Robustness case definitions incomplete')
 failures=[]
 for row in rows:
  name=row['case'];definition=definitions[name];model=repository_path(definition['model'])
  if sha(model/'robot.xml')!=definition['model_sha256']:raise ValueError('Robustness variant model hash mismatch')
  retargeted=dict(expected_gait,model_id=json.loads((model/'profile.json').read_text())['model_id'])
  folder=repository_path(row['trial']);m=validate_trial(folder,model,retargeted,30)
  if m.get('force_pulses')!=definition['pulses'] and not (not m.get('force_pulses') and not definition['pulses']):raise ValueError('Robustness force pulse mismatch')
  measured=assess(m,direction,.15)
  for key,value in measured.items():
   if row.get(key)!=value:raise ValueError('Robustness assessment differs from archived metrics: '+name+'/'+key)
  for key,value in [('mass_kg',m['stability']['robot_mass_kg']),('body_tilt_deg',m['maximum_body_tilt_deg']),('joint_margin_rad',m['minimum_joint_limit_margin_rad']),('nonfoot_ground_contact_steps',m['stability']['nonfoot_ground_contact_steps'])]:
   if row.get(key)!=value:raise ValueError('Robustness reported measurement mismatch: '+name+'/'+key)
  if not measured['valid']:failures.append(name)
 declared=winner.get('robustness_failed_cases')
 if not isinstance(declared,list) or len(declared)!=len(set(declared)) or sorted(declared)!=sorted(failures):raise ValueError('Declare every actual robustness failed case exactly')
 if summary.get('all_cases_pass')!=(not failures):raise ValueError('Robustness all-cases flag is inaccurate')
 return failures


def validate_selection(data):
 if data['model_id']!='me193-cad-mass-v5':raise ValueError('Expected v5 mass model')
 if repository_path(data['model_dir'])!=MODEL.resolve():raise ValueError('Wrong model directory')
 repository_path(data['mass_estimates'])
 totals=dict(optimizer_physics=0,warm_physics=0,invalid_ik=0)
 for study in data['studies']:
  folder=repository_path(study);completion=json.loads((folder/'complete.json').read_text())
  if completion.get('completed') is not True and completion.get('complete') is not True:raise ValueError('Formal study incomplete')
  for key in totals:totals[key]+=completion[key]
 for declared,actual in [('formal_optimizer_physics_calls','optimizer_physics'),('warm_observations_separate','warm_physics'),('rejected_ik_proposals','invalid_ik')]:
  if declared in data and data[declared]!=totals[actual]:raise ValueError('Declared optimizer count differs: '+declared)
 if 'formal_optimizer_audit' in data:
  audit=json.loads(repository_path(data['formal_optimizer_audit']).read_text())
  if audit.get('complete') is not True or audit.get('passed_for_observed_records') is not True or audit.get('unique_optimizer_physics_calls')!=totals['optimizer_physics']:raise ValueError('Independent optimizer audit incomplete or inconsistent')
 for path,digest in data.get('source_reports',{}).items():
  if sha(repository_path(path))!=digest:raise ValueError('Selection source report hash stale: '+path)
 for directory in data['matched_baselines'].values():validate_trial(repository_path(directory),duration=60)
 for label,directory in data.get('forward_videos',{}).items():
  if label not in ('forward_fast','forward_straight') or label not in data['matched_baselines']:raise ValueError('Forward movie has no matching named baseline')
  baseline=repository_path(data['matched_baselines'][label]);gait=checked_gait(baseline/'gait.json')
  validate_trial(repository_path(directory),expected_gait=gait,duration=60)
  validate_video(repository_path(directory),expected_reference=baseline)
 candidates=list(data['winners'].items())+[(record['direction'],record) for record in data.get('turn_alternatives',{}).values()]
 for direction,winner in candidates:
  if direction not in ('left','right') or winner.get('direction')!=direction or winner['passed'] is not True or winner['improved'] is not True:raise ValueError('Only accepted directional improvements may be winners')
  expected_gait=checked_gait(repository_path(winner['gait']),digest=winner['gait_sha256'])
  for key in ('nominal60','video'):
   trial=repository_path(winner[key]);m=validate_trial(trial,expected_gait=expected_gait,duration=60 if key=='nominal60' else 30)
   sign=1 if direction=='left' else -1
   gates=[not m['fallen'],m['feet_never_inverted'],m['minimum_joint_limit_margin_rad']>=.03,m['maximum_body_tilt_deg']<=10,
    m['foot_lift']['all_feet_lift'],m['foot_lift']['complete_cycles']>=3,sign*m['unwrapped_heading_change_deg']>3,
    m['stability']['nonfoot_ground_contact_steps']==0,m['stability']['max_com_excursion_m']<=.15]
   if not all(gates):raise ValueError('Selected trial failed physical/direction/excursion gates')
  validate_video(repository_path(winner['video']))
  baseline_path=repository_path(winner['reference_baseline'])
  if winner['reference_baseline'] not in data['matched_baselines'].values():raise ValueError('Reference baseline is not a declared matched baseline')
  validate_trial(baseline_path,duration=60)
  measured=observations(repository_path(winner['nominal60']),direction);baseline=observations(baseline_path,direction)
  if measured['yaw_deg_s']<=baseline['yaw_deg_s']+1e-9:raise ValueError('Winner is not numerically faster than its matched baseline')
  if measured['excursion_m']>min(.15,baseline['excursion_m'])+1e-9:raise ValueError('Winner excursion exceeds baseline or0.15m bound')
  audit=json.loads(repository_path(winner['cad_audit']).read_text())
  if audit.get('scan_complete') is not True:raise ValueError('CAD audit incomplete')
  if audit.get('model_id')!=data['model_id']:raise ValueError('CAD audit model identity differs')
  if repository_path(audit['trial_dir'])!=repository_path(winner['nominal60']):raise ValueError('CAD actual poses came from a different trial')
  checked_gait(repository_path(audit['source_gait']),expected_gait,audit['source_sha256'])
  def check_interference(value):
   if isinstance(value,dict):
    if value.get('new_interferences') or value.get('hits'):raise ValueError('CAD audit found interference')
    for child in value.values():check_interference(child)
   elif isinstance(value,list):
    for child in value:check_interference(child)
  check_interference(audit)
  if not isinstance(audit.get('phase_samples'),int) or audit['phase_samples']<8:raise ValueError('CAD sample coverage missing')
  for stage in ('commanded_cycle','actual_cycle'):
   if sum(s.get('stage')==stage for s in audit.get('samples',[]))!=audit['phase_samples']:raise ValueError('CAD '+stage+' coverage incomplete')
  validate_robustness(winner,direction,expected_gait)
 return data


def validate_video(folder,expected_reference=None):
 movie=folder/'gait.mp4';validation=folder/'video_validation.json'
 if not movie.is_file() or not validation.is_file():raise ValueError('Movie or decoded-video validation missing')
 record=json.loads(validation.read_text());m=validate_trial(folder)
 if record.get('physics_differences')!={}:raise ValueError('Movie physics differs from reference or comparison absent')
 if record.get('movie_sha256')!=sha(movie):raise ValueError('Decoded movie hash mismatch')
 frames=record.get('frames',0);fps=record.get('fps',0)
 if isinstance(frames,bool) or not isinstance(frames,int) or frames<=0 or isinstance(fps,bool) or not isinstance(fps,(int,float)) or not math.isfinite(fps) or fps<=0:raise ValueError('Movie was not successfully decoded')
 if m['duration_s']<30 or abs(frames/fps-m['duration_s'])>1/fps+1e-9 or not math.isclose(record.get('duration_s',0),frames/fps,abs_tol=1e-9):raise ValueError('Movie duration/frame count mismatch')
 if record.get('all_feet_lift') is not True or not m['foot_lift']['all_feet_lift']:raise ValueError('Movie lift check failed')
 if record.get('speed_cm_s')!=m['speed_cm_s']:raise ValueError('Movie reported speed differs from metrics')
 if not isinstance(record.get('reference'),str) or not record['reference']:raise ValueError('Movie physics reference missing')
 reference=repository_path(record['reference'])
 if expected_reference is not None and reference!=expected_reference.resolve():raise ValueError('Movie references a different named baseline')
 ref=validate_trial(reference,expected_gait=checked_gait(folder/'gait.json'),duration=m['duration_s'])
 for key in set(m)|set(ref):
  if key!='runner_sha256' and m.get(key)!=ref.get(key):raise ValueError('Movie physics/reference mismatch: '+key)
 for name in ('frame_sequence.png','motor_telemetry.png'):
  if not (folder/name).is_file():raise ValueError('Linked video presentation asset missing: '+name)
 return record

def main():
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('--prepare-mass-only',action='store_true')
 args=parser.parse_args()
 if args.prepare_mass_only:prepare_mass()
 else:package()

if __name__=='__main__':main()

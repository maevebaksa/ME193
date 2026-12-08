"""Summarize distinct reserve-forward search stages without rerunning physics."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]

def main():
 out=ROOT/'artifacts/cad_motor_reserve_v1/forward';formal=json.loads((out/'formal_v2/complete.json').read_text());local=json.loads((out/'speed_local_v1/complete.json').read_text());best=local['best']
 history=local['history'];fig,axes=plt.subplots(1,2,figsize=(12,4.8),layout='constrained')
 colors=['#377c92' if r['valid'] else '#b75a56' for r in history];x=[r['proposal'] for r in history]
 axes[0].scatter(x,[r['speed_cm_s'] for r in history],c=colors);axes[0].plot(x,[r['best_speed_cm_s'] for r in history],color='#377c92',label='Best short-trial qualifying speed');axes[0].set(xlabel='Separate local trial',ylabel='COM speed (cm/s)',title='Speed-only local refinement');axes[0].legend()
 axes[1].scatter(x,[r['peak_utilization'] for r in history],c=colors);axes[1].axhline(.8,color='black',linestyle='--',label='Hard limit 0.8');axes[1].set(xlabel='Separate local trial',ylabel='Peak raw PD / minimum estimated envelope',title='No torque-reserve relaxation');axes[1].legend()
 fig.suptitle('Ten local trials; blue passes short-trial gates, red fails; long holdouts separate')
 fig.savefig(out/'speed_local_v1/local_search.png',dpi=160);plt.close(fig)
 checkpoint=json.loads((out/'formal_v2/progress.json').read_text())
 text=f'''# Forward optimization with modeled motor reserve

## Current evidence

The fastest short-trial candidate from the completed speed-only refinement is `{best['record_path']}`: **{best['metrics']['speed_m_s']*100:.6f} cm/s**, peak utilization **{best['metrics']['stability']['motor_reserve']['peak_utilization']:.6f}**. Long-run results are listed separately below; short-trial qualification never overrides a failed holdout.

The earlier formal winner, `formal_v2/hillclimb_19502/proposal_0009.json`, passed the automatic 30-second check and an independently run 60-second check. The 60-second result was reused with exact gait equality and source hashes in `formal_v2/verification/best_60s.json`, rather than simulated twice. Its verified speed is approximately 0.521052 cm/s; startup demand is reported separately from the post-settle qualification window.

## Search accounting

- Initial protocol: 23 completed random/hill calls, stopped at a flat feasibility score. `formal_v1/STOPPED_PROTOCOL_REVISION.json` preserves counts and the interruption record.
- Revised formal comparison: **{formal['optimizer_physics']} physics calls**, two methods × two independent seeds × 16 evaluations. It found {len(formal['qualified_candidates'])} short-trial qualifying observations. IK rejections: {checkpoint['invalid_proposals']}; these are not physics trials.
- The revised common warm pool reused 42 existing observations without repeating their physics. Continuous clearance and unloading penalties improved ranking of infeasible candidates; the motor/tracking/lift gates were not weakened. Revision2 explicitly includes a 10-degree body-tilt gate.
- An aborted initial revision2 seed attempt is preserved under `formal_v2/aborted_seed_reuse`. Its three completed exploratory records are outside the fresh-seed formal comparison; two repeated earlier random commands. Do not count them as additional independent formal observations.
- Separate speed-only local method: **{local['physics_calls']} trials**, frequency/stroke coordinates only, seeded by the qualifying formal winner. No error bars or independent-seed claim applies to this local method.
- Static holds, unloading diagnostics, parent-coordinated probes and holdout verifications are separate from both optimizer budgets.

## Hard requirements and interpretation

All ten actuators are checked at every post-settle physics step. Raw PD effort must remain at most 0.8 of the smaller estimated available torque at achieved speed and mean slew-limited target speed. Per-joint tracking RMS must be at most3 degrees and peak at most6 degrees. Speed/enforced-saturation checks also apply. Actual lifting, no fall/inversion/non-foot ground contact, joint margin, forward direction and heading/lateral bounds remain required.

This is model-based reserve, not measured load factor of safety or a continuous servo/thermal rating. No voltage, torque limit, controller gains, CAD joint ranges or robot mass were strengthened to obtain the result. The source model remains `me193-cad-mass-v5` at the 6 V reference assumptions.

Use `formal_v2/learning_curves.png` for the two-seed random/hill comparison and `speed_local_v1/local_search.png` for the separate local method. Their iteration axes must not be combined. Exact failures and source snapshots remain beside each study.
'''
 (out/'REPORT.md').write_text(text,encoding='utf-8')
 holdouts=[]
 for folder in sorted((ROOT/'artifacts/cad_motor_reserve_v1/holdouts').glob('forward*')):
  if not (folder/'qualification.json').exists() or not (folder/'metrics.json').exists():continue
  q=json.loads((folder/'qualification.json').read_text());m=json.loads((folder/'metrics.json').read_text())
  holdouts.append((folder.name,m['speed_m_s']*100,m['stability']['motor_reserve']['peak_utilization'],q['nominal_qualified']))
 if holdouts:
  text+='\n## Independent long-run checks\n\n| Holdout | COM cm/s | Peak utilization | Nominal qualification |\n|---|---:|---:|---|\n'
  for name,speed,util,valid in holdouts:text+=f'| {name} | {speed:.6f} | {util:.6f} | {"PASS" if valid else "FAIL — not recommended"} |\n'
  text+='\nShort-trial qualification does not override a failed long holdout. The 0.743 cm/s local candidate failed its 60-second reserve check (peak≈0.80768), so it is not a verified improvement.\n'
 grid_path=out/'speed_grid_v2/complete.json'
 if grid_path.exists():
  grid=json.loads(grid_path.read_text());rows=[r for r in grid['results'] if not r['invalid_ik']]
  fig,ax=plt.subplots(figsize=(10,6),layout='constrained')
  for row in rows:
   p=row['parameters'];ax.scatter(p['frequency_hz'],p['stroke_m']*1000,c='#377c92' if row['valid'] else '#b75a56',s=80,marker='o' if row['valid'] else 'x')
   ax.annotate(f"{row['metrics']['speed_m_s']*100:.3f}",(p['frequency_hz'],p['stroke_m']*1000),xytext=(5,5),textcoords='offset points',fontsize=8)
  ax.set(xlabel='Frequency (Hz)',ylabel='Stroke (mm)',title='Coupled speed grid — labels are COM cm/s\nBlue: short-trial qualified; red: failed; long verification separate')
  ax.margins(.15);fig.savefig(out/'speed_grid_v2/coupled_grid.png',dpi=160);plt.close(fig)
  b=grid['best'];text+=f"\n## Separate coupled speed grid\n\n{grid['new_physics_calls']} new physics calls, {grid['completed_proposals']} declared proposals; exact matches can reuse prior observations. Its fastest short-trial candidate is `{b['record_path']}` at {b['metrics']['speed_m_s']*100:.6f} cm/s with peak utilization {b['metrics']['stability']['motor_reserve']['peak_utilization']:.6f}. Only a passing long holdout can promote it. See `speed_grid_v2/coupled_grid.png`; these trials are not included in the two-seed formal curves.\n"
 (out/'REPORT.md').write_text(text,encoding='utf-8')
 print('Updated reserve-forward report and local plot; no physics')

if __name__=='__main__':main()

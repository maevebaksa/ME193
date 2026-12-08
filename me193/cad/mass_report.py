"""Derive a concise mass budget and static support estimate from the built model."""
from pathlib import Path
from collections import defaultdict
import json

def report(model_dir='models/cad_clearance', out='artifacts/cad_clearance_inspection', document='docs/cad-clearance-mass-report.md'):
    import numpy as np
    import mujoco
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    model_dir=Path(model_dir);out=Path(out);out.mkdir(parents=True,exist_ok=True)
    manifest=json.loads((model_dir/'manifest.json').read_text());values=defaultdict(float);counts=defaultdict(int)
    lower=upper=0.
    for c in manifest['components']:
        if not c['included_robot']:continue
        values[c['mass_category']]+=c['mass_kg'];counts[c['mass_category']]+=1
        if 'print_estimate' in c:lower+=c['print_estimate']['mass_range_kg'][0];upper+=c['print_estimate']['mass_range_kg'][1]
    profile=json.loads((model_dir/'profile.json').read_text())
    model=mujoco.MjModel.from_xml_path(str(model_dir/'robot.xml'));data=mujoco.MjData(model)
    for _ in range(1500):mujoco.mj_step(model,data)
    mujoco.mj_forward(model,data);base=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'base');com=data.subtree_com[base].copy()
    suffix='_foot_centroid' if profile.get('passive_joints') else '_toe'
    foot_positions={leg:data.site(leg+suffix).xpos.copy() for leg in ('fl','fr','rl','rr')}
    front=np.mean([foot_positions[x][0] for x in ('fl','fr')]);rear=np.mean([foot_positions[x][0] for x in ('rl','rr')]);fraction=(com[0]-rear)/(front-rear)
    static=dict(settle_duration_s=3,whole_robot_com_world_m=com.tolist(),foot_centroid_positions_world_m={k:v.tolist() for k,v in foot_positions.items()},
                front_support_x_m=float(front),rear_support_x_m=float(rear),estimated_front_load_fraction=float(fraction),
                estimated_rear_load_fraction=float(1-fraction),method='2D static moment balance at average foot-centroid X; not measured ground reaction force')
    total=manifest['total_mass_kg'];nonpla=total-values['pla'];summary=dict(categories_kg=dict(values),total_mass_kg=total,total_mass_lb=total/.45359237,
        pla_sensitivity_kg=[lower,upper],total_with_only_pla_sensitivity_kg=[nonpla+lower,nonpla+upper],static_support=static)
    summary['model_id']=profile['model_id']
    (out/'mass_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    labels=['PLA printed parts','10 complete servos','Battery','Electronics boards','Pump + valve','3 TPE fingers']
    weights=[values['pla'],values['lx16a'],values['battery'],sum(values[x] for x in ('yynmos_4','zk_jva_12kx','adafruit_lsm6dsox_lis3mdl_4517','raspberry_pi_4_model_b','buslinker_v2_2')),values['diminus_dc6v_air_pump']+values['solenoid_0520f_6v'],values['soft_gripper_tpe']]
    fig,ax=plt.subplots(figsize=(10,5));bars=ax.barh(labels[::-1],np.array(weights[::-1])*1000,color=['#f2ad4b','#6682a5','#6682a5','#3d8790','#3d8790','#36a1ad'])
    for bar,w in zip(bars,weights[::-1]):ax.text(w*1000+15,bar.get_y()+bar.get_height()/2,f'{w*1000:.1f} g',va='center')
    ax.set_xlim(0,1800);ax.set_xlabel('Estimated mass (grams)');ax.set_title(f'CAD-derived robot mass budget: {total:.3f} kg / {total/.45359237:.2f} lb',loc='left',fontweight='bold');ax.spines[['top','right']].set_visible(False);ax.grid(axis='x',alpha=.18);ax.set_axisbelow(True)
    fig.text(.01,.01,'PLA shell/infill is estimated; purchased weights have revision uncertainty. Golfball, wires, tubing and absent fasteners excluded.',fontsize=9);fig.tight_layout(rect=[0,.04,1,1]);fig.savefig(out/'mass_breakdown.png',dpi=180);plt.close(fig)
    lines=['# ME193 CAD mass budget','',f'Current estimate: **{total:.3f} kg ({total/.45359237:.2f} lb)**, excluding the external golfball and components absent from CAD. This is a model estimate, not a scale measurement.','', '| Component group | Count / scope | Estimated mass | Basis |','|---|---|---:|---|',
      f'| PLA printed structure | {counts["pla"]} CAD parts | {values["pla"]*1000:.1f} g | CAD solid volume + shell/core estimate |',
      '| LX-16A servos | 10 complete assemblies | 540.0 g | 54 g manufacturer variant; older variant 52 g |',
      '| Battery | 1 | 362.9 g | User supplied 0.8 lb |',
      '| Raspberry Pi 4 | 1 complete board | 46.0 g | Official published weight |',
      '| Adafruit IMU | 1 complete board | 1.7 g | Matching distributor |',
      '| YYNMOS-4 MOSFET module | 1 | 27.0 g | Matching retailer |',
      '| ZK-JVA-12KX converter | 1 | 80.0 g | Matching-model distributor; brand variant uncertain |',
      '| BusLinker V2.2 | 1 | 10.0 g | Estimate from V3.0; weigh actual V2.2 |',
      '| DIMINUS 6 V air pump | 1 | 60.0 g | Retailer single-pump weight; exact variant uncertain |',
      '| 0520F solenoid valve | 1 | 18.0 g | 6 V valve confirmed by user; retailer lists 18.02 g |',
      f'| TPE pneumatic fingers | 3 | {values["soft_gripper_tpe"]*1000:.1f} g | Actual CAD solid volume; user specified 100% infill and PLA-equivalent density |',
      f'| **Total** | **Robot only** | **{total*1000:.1f} g** | **Calculated from the above** |','',
      '## What the print estimate means','',
      'PLA uses 1240 kg/m³ and material volume `shell + 0.4 × core`. Four 0.4 mm-width walls imply 1.6 mm side shells; five 0.2 mm layers imply 1.0 mm top/bottom skins. Without print orientation or slicer totals, the model uses clipped surface area ×1.3 mm as shell volume. Modeled cavities and holes are excluded from the solid volume. Thin-shell overlap and orientation remain approximations; inertia homogenizes density within each printed part.','',
      f'Using 1.0–1.6 mm effective shells and 1170–1240 kg/m³ PLA density gives **{lower:.3f}–{upper:.3f} kg** for PLA. Holding every other mass fixed gives **{nonpla+lower:.3f}–{nonpla+upper:.3f} kg total**. This is a deliberate engineering sensitivity range, **not a confidence interval**; it does not include unmodeled fasteners/tubing/wires or purchased-part uncertainty.','',
      'The three soft fingers preserve their pneumatic voids and use the requested TPE 100% infill with PLA-equivalent density. Equal density is a user assumption, not a TPE material datasheet or a mechanical stiffness claim.','',
      '## Approximate support balance','',
      f'After 3 seconds settling at zero CAD joint targets, whole-robot COM is ({com[0]:.4f}, {com[1]:.4f}, {com[2]:.4f}) m in the simulation world. Mean front/back foot-centroid x positions are {front:.4f} and {rear:.4f} m. A two-support static moment balance estimates **{fraction*100:.1f}% of weight on the front pair and {(1-fraction)*100:.1f}% on the rear pair**, or about {fraction*total*9.81:.1f} N front and{(1-fraction)*total*9.81:.1f} N rear.','',
      'This uses foot-centroid locations rather than exact pressure centers, and is not a force-sensor measurement or a dynamic load prediction. The fixed-command rear joints can deflect under finite servo stiffness. Static joint gravity generalized forces alone would not equal required support torque because the ground contacts share load; no unsupported motor-capability conclusion is drawn from the mass table.','',
      '## Counting and remaining measurements','',
      'The CAD contains ten physical servo assemblies, each with three geometry pieces; each receives 54 g **once**, distributed across those pieces by volume. Raspberry Pi and IMU subparts likewise share one complete-board mass. Neither duplicated STEP definitions nor imported chips/connectors create extra whole-board masses. The golfball is excluded unless explicitly modeled as a carried payload.','',
      'Weigh or obtain slicer extrusion volume for printed parts, then weigh the actual pump, valve, converter, BusLinker and battery. Add wiring, pneumatic tubing, fittings, screws, adhesives and other parts absent from CAD. Servo horn/coupler allocation assumes the complete 54 g mass covers the represented pieces; weigh accessories if the quoted servo weight excludes them.','',
      f'Detailed sources and confidence labels: [component mass sources](component-mass-sources.md). Assembly ownership, per-part calculations and full inertia tensors: `{model_dir.as_posix()}/manifest.json`. Machine-readable budget and support estimate: `{out.as_posix()}/mass_summary.json`.',
      '', 'The current feet rotate freely on passive pins. Foot-centroid locations are observed after settling, not fixed offsets of the lower leg. The support estimate uses centroid positions rather than actual centers of pressure; it is not a gait performance result.']
    Path(document).write_text('\n'.join(lines)+'\n',encoding='utf-8')
    print(json.dumps(summary,indent=2))

if __name__=='__main__':report()

"""One-factor sensitivity tests: pad friction, pin damping and printed-part mass."""
import argparse,copy,csv,hashlib,json,shutil,sys
from pathlib import Path
import xml.etree.ElementTree as ET
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from me193.sim.runner import run_trial
from scripts.run_quadruped_study import qualifies

def write(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,indent=2)+'\n')
def vector(x):return ' '.join(format(float(v),'.15g') for v in x)

def variant(source,out,label,damping=None,mass_bound=None):
    shutil.copytree(source,out,dirs_exist_ok=True,ignore=shutil.ignore_patterns('robot.urdf'))
    profile=json.loads((out/'profile.json').read_text());root=ET.parse(out/'robot.xml').getroot()
    identity=profile['model_id']+'-'+label;profile['model_id']=identity;root.set('model',identity)
    profile['sensitivity_scenario']=dict(label=label,pin_damping=damping,printed_mass_bound=mass_bound,not_a_hardware_reconfiguration=True)
    if damping is not None:
        for name,p in profile['passive_joints'].items():
            root.find(f".//joint[@name='{name}']").set('damping',str(damping));p['damping_Nm_s_rad']=damping
    if mass_bound is not None:
        manifest=json.loads((out/'manifest.json').read_text());components={c['id']:c for c in manifest['components']};total=0.
        for name,link in manifest['links'].items():
            parts=[components[n] for n in link['components']]
            masses=[c['print_estimate']['mass_range_kg'][mass_bound] if c.get('mass_category')=='pla' else c['mass_kg'] for c in parts]
            mass=sum(masses);center=sum(m*np.array(c['com_robot_m']) for m,c in zip(masses,parts))/mass;inertia=np.zeros((3,3))
            for m,c in zip(masses,parts):
                d=np.array(c['com_robot_m'])-center
                inertia+=np.array(c['inertia_com_kg_m2'])*(m/c['mass_kg'])+m*(np.dot(d,d)*np.eye(3)-np.outer(d,d))
            node=root.find(f".//body[@name='{name}']/inertial")
            node.set('mass',str(mass));node.set('pos',vector(center-np.array(link['origin_robot_m'])))
            node.set('fullinertia',vector([inertia[0,0],inertia[1,1],inertia[2,2],inertia[0,1],inertia[0,2],inertia[1,2]]));total+=mass
        profile['total_mass_kg']=total
        # The source manifest remains identified as the nominal component record;
        # variant mass/inertia is explicitly stored in this model XML/profile.
        profile['mass_variant_basis']='Each PLA component uses its recorded lower/upper print-estimate mass; other masses unchanged. Inertia rescales component density and recombines about the new link COM.'
    ET.indent(root);ET.ElementTree(root).write(out/'robot.xml',encoding='unicode');write(out/'profile.json',profile)
    return profile

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--study',default='artifacts/cad_quadruped_bracket');parser.add_argument('--out',default='artifacts/cad_bracket_assumptions');args=parser.parse_args()
    out=Path(args.out);out.mkdir(exist_ok=True);source=Path('models/cad_bracket');gait_path=Path(args.study)/'finalist.json';original=json.loads(gait_path.read_text());slew=float(original.get('metadata',{}).get('target_slew_rad_s',1.))
    inputs={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (gait_path,source/'robot.xml',source/'profile.json')}
    if (out/'inputs.json').exists() and json.loads((out/'inputs.json').read_text())!=inputs:raise ValueError('Input changed; use fresh sensitivity directory')
    write(out/'inputs.json',inputs);rows=[]
    cases=[('nominal',.8,None,None),('friction-low',.6,None,None),('friction-high',1.,None,None),('pin-damping-low',.8,.0003,None),('pin-damping-high',.8,.003,None),('pla-mass-low',.8,None,0),('pla-mass-high',.8,None,1)]
    for label,friction,damping,mass_bound in cases:
        model_dir=source;gait=copy.deepcopy(original)
        if damping is not None or mass_bound is not None:
            model_dir=out/'models'/label;profile=variant(source,model_dir,label,damping,mass_bound);gait['model_id']=profile['model_id']
        else:profile=json.loads((source/'profile.json').read_text())
        metrics=run_trial(gait,model_dir/'robot.xml',duration=30,settle=5,paddle_slew_rad_s=slew,
            pad_friction={leg+'_foot':[friction,.005,.0001] for leg in ('fl','fr','rl','rr')},record_dir=out/'trials'/label)
        rows.append(dict(case=label,friction=friction,pin_damping=.001 if damping is None else damping,mass_kg=profile['total_mass_kg'],speed_cm_s=metrics['speed_cm_s'],qualified=qualifies(metrics) and metrics['feet_never_inverted'],fallen=metrics['fallen'],maximum_heading_deg=metrics['maximum_heading_error_deg'],maximum_sole_tilt_deg=max(s['maximum_sole_tilt_deg'] for s in metrics['foot_orientation'].values())))
        print(label,rows[-1],flush=True)
    write(out/'summary.json',rows)
    with (out/'sensitivity.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(11,5));ax.barh([r['case'] for r in rows],[r['speed_cm_s'] for r in rows],color=['#268d83' if r['qualified'] else '#c66b42' for r in rows]);ax.set_xlabel('Whole-body centroid speed (cm/s)');ax.set_title('Fixed gait; one uncertain assumption changed at a time');fig.tight_layout();fig.savefig(out/'sensitivity.png',dpi=170);plt.close(fig)
    (out/'README.md').write_text('''# Assumption sensitivity, not parameter tuning for a faster headline

The selected gait and its target slew are fixed in all trials. Only one uncertain quantity changes per scenario. All trials retain the confirmed 6 V motor torque-speed envelope and CAD-derived passive stops. Colors show the same directional/clearance/orientation qualification as the nominal trial; speed alone does not establish robustness.

Friction is an unmeasured material assumption. Pin damping is an unmeasured passive-joint assumption. PLA mass bounds come from each component's existing print-estimate range; battery, motors, boards and TPE masses stay fixed. Each altered link's COM and inertia are recomputed from the component masses, not merely changed in a caption. Variant profiles/XML explicitly record the changes; their copied manifest is the nominal source component record.

These are deterministic one-factor tests, not statistical confidence intervals or an exhaustive combination of all uncertainties. Faster results under a favorable assumption do not replace the nominal optimized speed. Real pad friction, pin resistance and part weights still need measurement.
''',encoding='utf8')

if __name__=='__main__':main()

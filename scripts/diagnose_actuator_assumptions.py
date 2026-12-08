"""Fixed-command actuator sensitivity; altered cases are not hardware predictions."""
import copy
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from me193.sim.runner import run_trial
from me193.sim.quadruped import make_quadruped_gait
from scripts.run_quadruped_study import qualifies

OUT=Path('artifacts/cad_speed_diagnosis/actuator_sensitivity')


def write(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(data,indent=2)+'\n')


def main():
    global OUT
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',default=str(OUT))
    OUT=Path(parser.parse_args().out)
    OUT.mkdir(parents=True,exist_ok=True)
    source=Path('models/cad_bracket')
    profile=json.loads((source/'profile.json').read_text())
    sources={};snapshots={}
    for name in ('runner','clearance','quadruped'):
        p=Path('me193/sim')/(name+'.py');b=p.read_bytes()
        snapshots[name]=b;sources[str(p)]=hashlib.sha256(b).hexdigest()
    inputs={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in (
        source/'robot.xml',source/'profile.json',Path('artifacts/cad_lift_search/crawl_comparison/sources/gaits/cad-bracket/four-leg-fast.json'),
        Path('artifacts/cad_lift_search/finalist.json'),Path('artifacts/cad_lift_search/final_selection.json'))}
    previous=OUT/'manifest.json'
    if previous.exists():
        old_manifest=json.loads(previous.read_text())
        if old_manifest['source_hashes']!=sources or old_manifest.get('input_hashes')!=inputs:
            raise ValueError('Inputs changed since this study; preserve archived sources and use --out with a new directory')
    for name,b in snapshots.items():(OUT/(name+'_at_study.py')).write_bytes(b)
    # A separate archived runner changes only the braking-side torque envelope.
    # It never replaces the nominal runner or the nominal model.
    old='''limits=stall*np.maximum(0.,1.-np.abs(data.actuator_velocity[aids])/no_load)
                model.actuator_forcerange[aids,0]=-limits
                model.actuator_forcerange[aids,1]=limits'''
    new='''velocity=data.actuator_velocity[aids]
                model.actuator_forcerange[aids,0]=-stall*np.clip(1.+velocity/no_load,0.,1.)
                model.actuator_forcerange[aids,1]=stall*np.clip(1.-velocity/no_load,0.,1.)'''
    code=Path('me193/sim/runner.py').read_text()
    if code.count(old)!=1:raise ValueError('Nominal torque-envelope source changed; review diagnostic replacement')
    code=code.replace(old,new).replace("'symmetric_linear_estimate'","'current_limited_braking_estimate'")
    diagnostic=OUT/'braking_runner.py';diagnostic.write_text(code)
    spec=importlib.util.spec_from_file_location('me193.sim._braking_diagnostic',diagnostic)
    braking=importlib.util.module_from_spec(spec);spec.loader.exec_module(braking)
    lifting=json.loads(Path('artifacts/cad_lift_search/finalist.json').read_text())
    crawl=json.loads(Path('artifacts/cad_lift_search/crawl_comparison/sources/gaits/cad-bracket/four-leg-fast.json').read_text())
    selection=json.loads(Path('artifacts/cad_lift_search/final_selection.json').read_text())
    params=dict(selection['winner']['source']['parameters'],stroke_m=.09,frequency_hz=.8)
    aggressive=make_quadruped_gait(profile,**params)
    aggressive['metadata'].update(target_slew_rad_s=5.,paddle_slew_rad_s=5.)
    gaits={'crawl':crawl,'lift':lifting,'large_fast_lift':aggressive}
    cases=[('nominal',18.,.7,1.4709975,5.8177642,False),
           ('double_position_gain',36.,.7,1.4709975,5.8177642,False),
           ('half_velocity_gain',18.,.35,1.4709975,5.8177642,False),
           ('alternate_6V_stall_rating',18.,.7,1.6671305,5.8177642,False),
           ('braking_current_limit',18.,.7,1.4709975,5.8177642,True),
           ('idealized_actuator_diagnostic',100.,2.,10.,50.,False)]
    write(OUT/'manifest.json',dict(source_hashes=sources,input_hashes=inputs,duration_s=24,settle_s=4,initial_sole_clearance_m=.003,
         purpose='Isolate actuator-response assumptions with fixed gait commands. No altered scenario is a qualified hardware gait.',
         nominal_model_id=profile['model_id'],cases=cases,
         sources=['https://images-na.ssl-images-amazon.com/images/I/91DLnW8nTnL.pdf',
                  'https://www.hiwonder.com/products/lx-16a',
                  'https://www.maxongroup.com/en-in/knowledge-and-support/blog/id-1-q-vs-4-q-controllers-172804']))
    rows=[]
    for label,kp,kv,stall,speed,braking_case in cases:
        folder=OUT/'models'/label;folder.mkdir(parents=True,exist_ok=True)
        shutil.copytree(source/'meshes',folder/'meshes',dirs_exist_ok=True)
        root=ET.parse(source/'robot.xml').getroot();p=copy.deepcopy(profile)
        identity=profile['model_id']+'-diagnostic-'+label;p['model_id']=identity;root.set('model',identity)
        p['actuator'].update(torque_limit_nm=stall,speed_limit_rad_s=speed)
        p['diagnostic_only']=dict(case=label,kp=kp,kv=kv,no_hardware_claim=True)
        for actuator in root.findall('actuator/position'):
            actuator.set('kp',str(kp));actuator.set('kv',str(kv));actuator.set('forcerange',f'{-stall} {stall}')
        ET.indent(root);ET.ElementTree(root).write(folder/'robot.xml',encoding='unicode');write(folder/'profile.json',p)
        for family,original in gaits.items():
            gait=copy.deepcopy(original);gait['model_id']=identity
            trial=OUT/'trials'/f'{family}_{label}'
            if (trial/'metrics.json').exists():m=json.loads((trial/'metrics.json').read_text())
            else:
                runner=braking.run_trial if braking_case else run_trial
                m=runner(gait,folder/'robot.xml',duration=24,settle=4,record_dir=trial,
                         paddle_slew_rad_s=gait['metadata']['target_slew_rad_s'],initial_sole_clearance_m=.003)
            row=dict(family=family,case=label,speed_cm_s=m['speed_cm_s'],qualified_direction=qualifies(m) and m['feet_never_inverted'],
                     all_feet_lift=m['foot_lift']['all_feet_lift'],fallen=m['fallen'],heading_deg=m['maximum_heading_error_deg'],
                     lateral_m=m['lateral_displacement_m'],minimum_joint_margin_rad=m['minimum_joint_limit_margin_rad'],
                     altered_model_assumption=label!='nominal',hardware_validated=False,metrics_path=str(trial/'metrics.json'))
            rows.append(row);write(OUT/'summary.json',rows);print(row,flush=True)


if __name__=='__main__':main()

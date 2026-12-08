"""Matched crawl, arm-pose and target-rate trials; no publication or rendering."""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[key]='1'
import copy
import hashlib
import json
from pathlib import Path
import shutil
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
OUT=ROOT/'artifacts/cad_lift_search/crawl_comparison'
MODEL=ROOT/'models/cad_bracket/robot.xml'
SOURCE=ROOT/'gaits/cad-bracket/four-leg-fast.json'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def qualified(metrics):
    feet=metrics.get('foot_orientation',{})
    return bool(not metrics['fallen'] and metrics['speed_m_s']>0 and metrics['phase_aligned_base_speed_m_s']>0
        and abs(metrics['final_heading_change_deg'])<=15 and metrics['maximum_heading_error_deg']<=20
        and abs(metrics['lateral_displacement_m'])<=max(.02,.2*metrics['forward_displacement_m'])
        and metrics['minimum_joint_limit_margin_rad']>=.02 and len(feet)==4
        and all(not x['initial_inverted'] and x['inverted_steps']==0 for x in feet.values()))


def make_variant(original,pose,cap):
    from me193.shared import validate_gait
    gait=copy.deepcopy(original)
    gait['id']=f'crawl-{"extended" if pose==0 else "tucked"}-cap-{cap:g}'
    gait['name']=f'Matched crawl: arms {pose:g} rad, target cap {cap:g} rad/s'
    gait['metadata'].update(target_slew_rad_s=cap,comparison_arm_pose_rad={'arm_l':pose,'arm_r':pose},
        selection='Matched comparison only; not selected for publication',hardware_validated=False)
    for name in ('arm_l','arm_r'):
        gait['joints'][name].update(offset_rad=pose,amplitude_rad=0.,phase_rad=0.)
        for frame in gait['trajectory']['frames']:frame['positions'][name]=pose
    return validate_gait(gait)


def initial_mass_properties(gait,profile):
    import numpy as np
    import mujoco
    from me193.shared import sample_gait
    from me193.sim.clearance import FootLiftTracker
    model=mujoco.MjModel.from_xml_path(str(MODEL));data=mujoco.MjData(model)
    target=sample_gait(gait,0.)
    for name,value in target.items():
        jid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,name)
        data.qpos[model.jnt_qposadr[jid]]=value
    for leg,item in profile['legs'].items():
        jid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,leg+'_foot_pin')
        data.qpos[model.jnt_qposadr[jid]]=-target[item['hip_joint']]-target[item['knee_joint']]
    mujoco.mj_forward(model,data)
    tracker=FootLiftTracker(model,data,profile,1/gait['frequency_hz'],5.)
    ground=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'ground')
    normal=data.geom_xmat[ground].reshape(3,3)[:,2]
    data.qpos[:3]+=normal*(.003-min(tracker.clearances().values()))
    mujoco.mj_forward(model,data)
    base=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'base');bodies=[]
    for bid in range(1,model.nbody):
        parent=bid
        while parent not in (0,base):parent=int(model.body_parentid[parent])
        if parent==base:bodies.append(bid)
    masses=model.body_mass[bodies];positions=data.xipos[bodies]
    mass=float(masses.sum());center=(masses[:,None]*positions).sum(axis=0)/mass
    inertia=np.zeros((3,3))
    for bid,m in zip(bodies,masses):
        rotation=data.ximat[bid].reshape(3,3);offset=data.xipos[bid]-center
        inertia+=rotation@np.diag(model.body_inertia[bid])@rotation.T+m*(np.eye(3)*np.dot(offset,offset)-np.outer(offset,offset))
    rotation=data.xmat[base].reshape(3,3)
    return dict(total_mass_kg=mass,initial_com_world_m=center.tolist(),initial_com_base_frame_m=(rotation.T@(center-data.xpos[base])).tolist(),
        inertia_about_com_world_kg_m2=inertia.tolist(),principal_inertias_kg_m2=np.linalg.eigvalsh(inertia).tolist(),
        active_pose_rad=target,initial_sole_clearance_m=.003,
        interpretation='Aggregate mass properties at the actual initial commanded pose, before settling; not a claim of collision-free hardware posture or the time-varying settled inertia.')


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    sources=['me193/sim/runner.py','me193/sim/clearance.py','me193/sim/gaits.py','me193/shared.py',
        'models/cad_bracket/robot.xml','models/cad_bracket/profile.json','gaits/cad-bracket/four-leg-fast.json',
        'scripts/run_crawl_comparison.py']
    hashes={name:sha(ROOT/name) for name in sources}
    manifest=dict(model_id='me193-cad-bracket-v3',source_hashes=hashes,arms_rad=[0.,-.6],target_caps_rad_s=[3.,4.,5.],
        duration_s=30.,settle_s=5.,initial_sole_clearance_m=.003,servo_voltage_v=6,
        pad_friction='Explicit model defaults: all four feet mu0.8; no per-trial override',
        selection='Compare qualified30s candidates against matched extended-arms cap3 reference; verify best improved candidate and reference at60s. No automatic publication.')
    path=OUT/'manifest.json'
    if path.exists() and json.loads(path.read_text())!=manifest:raise ValueError('Study inputs changed; preserve prior study and use another directory')
    write(path,manifest)
    for name in sources:
        target=OUT/'sources'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(ROOT/name,target)
    from me193.sim.runner import run_trial
    original=json.loads(SOURCE.read_text());profile=json.loads((MODEL.parent/'profile.json').read_text())
    rows=[];mass_properties={}
    def stable():
        if any(sha(ROOT/name)!=digest for name,digest in hashes.items()):raise RuntimeError('A study source changed while running; stop and review archived sources')
    def run(gait,directory,duration):
        stable()
        path=directory/'metrics.json'
        if path.exists():return json.loads(path.read_text())
        cap=gait['metadata']['target_slew_rad_s']
        result=run_trial(gait,MODEL,duration=duration,settle=5,record_dir=directory,video=False,
            paddle_slew_rad_s=cap,initial_sole_clearance_m=.003)
        stable();return result
    for pose,label in ((0.,'extended'),(-.6,'tucked')):
        mass_properties[label]=initial_mass_properties(make_variant(original,pose,3.),profile)
        for cap in (3.,4.,5.):
            gait=make_variant(original,pose,cap);folder=OUT/f'{label}_cap_{cap:g}_30s'
            print('Running',folder.name,flush=True)
            metrics=run(gait,folder,30.)
            row=dict(arm_pose=label,arm_pose_rad=pose,target_slew_rad_s=cap,gait=gait,metrics=metrics,qualified=qualified(metrics),evidence_directory=folder.relative_to(ROOT).as_posix())
            rows.append(row);write(OUT/'partial_results.json',rows)
            print(folder.name,'COMcm/s',metrics['speed_cm_s'],'basecm/s',100*metrics['phase_aligned_base_speed_m_s'],
                'yaw',metrics['final_heading_change_deg'],'qualified',row['qualified'],'all_feet_lift',(metrics.get('foot_lift') or {}).get('all_feet_lift'),flush=True)
    reference=rows[0];eligible=[row for row in rows if row['qualified']]
    best=max(eligible,key=lambda row:row['metrics']['phase_aligned_base_speed_m_s']) if eligible else None
    verified=[]
    if best and best is not reference and best['metrics']['phase_aligned_base_speed_m_s']>reference['metrics']['phase_aligned_base_speed_m_s']:
        for row in (reference,best):
            folder=OUT/f"{row['arm_pose']}_cap_{row['target_slew_rad_s']:g}_60s"
            print('Long verification',folder.name,flush=True)
            metrics=run(row['gait'],folder,60.)
            verified.append(dict(source=row,metrics=metrics,qualified=qualified(metrics),evidence_directory=folder.relative_to(ROOT).as_posix()))
    write(OUT/'mass_properties.json',mass_properties)
    report=dict(manifest=manifest,trials=rows,matched_reference=reference,best_30s=best,verification_60s=verified,mass_properties=mass_properties,
        published=False,note='All trials include3mm initial whole-foot clearance and5s settling. Compare against this matched reference, not older trials with different initialization. Actual lift qualification is a separate metric, not implied by forward speed.')
    write(OUT/'summary.json',report)
    print('Complete:',OUT,flush=True)


if __name__=='__main__':main()

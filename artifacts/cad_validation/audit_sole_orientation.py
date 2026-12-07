"""Independent per-step candidate certification, including active joint stops."""
import json,hashlib,math,sys
from pathlib import Path
import numpy as np
import mujoco as mj
from me193.shared import sample_gait,validate_gait
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'artifacts/cad_validation'

def main():
    source=ROOT/sys.argv[1]
    gait=validate_gait(json.loads((source/'gait.json').read_text()))
    recorded=json.loads((source/'gait.json').read_text());metrics=json.loads((source/'metrics.json').read_text())
    behavioral_keys=('schema_version','model_id','frequency_hz','joints','trajectory')
    assert all(gait[k]==recorded[k] for k in behavioral_keys)
    fixed=['arm_l','arm_r']
    for frame in gait['trajectory']['frames']:
        assert all(frame['positions'][n]==gait['trajectory']['frames'][0]['positions'][n] for n in fixed)
    modelpath=ROOT/'models/cad_passive/robot.xml';profilepath=ROOT/'models/cad_passive/profile.json'
    assert hashlib.sha256(modelpath.read_text().encode()).hexdigest()==metrics['model_sha256']
    assert hashlib.sha256(profilepath.read_bytes()).hexdigest()==metrics['profile_sha256']
    for path,digest in metrics['asset_sha256'].items():assert hashlib.sha256((modelpath.parent/path).read_bytes()).hexdigest()==digest
    profile=json.loads(profilepath.read_text());model=mj.MjModel.from_xml_path(str(modelpath));data=mj.MjData(model)
    for name,values in metrics['pad_friction'].items():model.geom_friction[model.geom(name).id]=values
    names=list(gait['joints']);jids=[model.joint(n).id for n in names];aids=[model.actuator(n).id for n in names];qids=model.jnt_qposadr[jids]
    target=sample_gait(gait,0);data.qpos[qids]=[target[n] for n in names];data.ctrl[aids]=data.qpos[qids];mj.mj_forward(model,data)
    passive_ids=[model.joint(n).id for n in profile['passive_joints']];passive_dofs=model.jnt_dofadr[passive_ids];passive_qids=model.jnt_qposadr[passive_ids]
    foot_audit={leg:dict(min_down_cos=1.,max_down_cos=-1.,upside_down_steps=0,upside_down_contact_steps=0,contact_steps=0,first_upside_down_s=None) for leg in ('fl','fr','rl','rr')}
    actual_samples=[];passive_samples=[];max_passive_actuator_torque=0.;fallen=False
    margins=np.full(len(names),np.inf);active_stops=0;start=None;heading_previous=None;heading=0.;maxheading=0.;base=model.body('base').id;cycleend=None;cycles=0
    for _ in range(round(metrics['duration_s']/.002)):
        desired=sample_gait(gait,max(0,float(data.time)-metrics['settle_s']));target={n:target[n]+np.clip(desired[n]-target[n],-.002,.002) for n in names}
        data.ctrl[aids]=[target[n] for n in names]
        limits=profile['actuator']['torque_limit_nm']*np.maximum(0,1-np.abs(data.actuator_velocity[aids])/profile['actuator']['speed_limit_rad_s'])
        model.actuator_forcerange[aids,0]=-limits;model.actuator_forcerange[aids,1]=limits
        mj.mj_step(model,data);mj.mj_forward(model,data)
        for leg,entry in foot_audit.items():
            down=float(data.body(leg+'_pad').xmat[8]);gid=model.geom(leg+'_foot').id
            contact=any(gid in (c.geom1,c.geom2) and (model.geom_bodyid[c.geom1]==0 or model.geom_bodyid[c.geom2]==0) for c in data.contact)
            entry['min_down_cos']=min(entry['min_down_cos'],down);entry['max_down_cos']=max(entry['max_down_cos'],down)
            entry['upside_down_steps']+=int(down<0);entry['contact_steps']+=int(contact);entry['upside_down_contact_steps']+=int(contact and down<0)
            if down<0 and entry['first_upside_down_s'] is None:entry['first_upside_down_s']=float(data.time)
        margins=np.minimum(margins,np.minimum(data.qpos[qids]-model.jnt_range[jids,0],model.jnt_range[jids,1]-data.qpos[qids]))
        active_stops+=int(np.any(data.efc_type[:data.nefc]==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)))
        if data.time<metrics['settle_s']:continue
        actual_samples.append(data.qpos[qids].copy());passive_samples.append(data.qpos[passive_qids].copy())
        max_passive_actuator_torque=max(max_passive_actuator_torque,float(np.max(np.abs(data.qfrc_actuator[passive_dofs]))))
        fallen=fallen or data.xpos[base,2]<profile['fall_height_m'] or data.xmat[base,8]<math.cos(math.radians(65))
        com=data.subtree_com[base].copy();basepos=data.xpos[base].copy()
        if start is None:start=(float(data.time),com.copy(),basepos.copy())
        yaw=math.atan2(data.xmat[base,3],data.xmat[base,0])
        if heading_previous is not None:heading+=math.atan2(math.sin(yaw-heading_previous),math.cos(yaw-heading_previous))
        heading_previous=yaw;maxheading=max(maxheading,abs(heading))
        cycle=int((data.time-start[0]+1e-9)*gait['frequency_hz'])
        if cycle>cycles:cycles=cycle;cycleend=(float(data.time),com.copy(),basepos.copy())
    elapsed=float(data.time)-start[0];delta=com-start[1]
    result=dict(source=str(source.relative_to(ROOT)),duration_s=metrics['duration_s'],foot_orientation=foot_audit,exact_behavior_matches_record=True,
        actual_joint_ranges_rad=dict(zip(names,np.ptp(actual_samples,axis=0).tolist())),passive_joint_ranges_rad=dict(zip(profile['passive_joints'],np.ptp(passive_samples,axis=0).tolist())),maximum_passive_actuator_torque_Nm=max_passive_actuator_torque,fallen=bool(fallen),asset_hashes_verified=len(metrics['asset_sha256']),active_joint_limit_constraint_steps=active_stops,
        joint_margin_rad=dict(zip(names,margins.tolist())),minimum_joint_margin_rad=float(margins.min()),
        speed_cm_s=float(delta[0]/elapsed*100),forward_m=float(delta[0]),lateral_m=float(delta[1]),maximum_heading_error_deg=math.degrees(maxheading),
        final_heading_deg=math.degrees(heading),phase_base_cm_s=float((cycleend[2][0]-start[2][0])/(cycleend[0]-start[0])*100))
    assert active_stops==0 and margins.min()>.02
    assert not fallen and max_passive_actuator_torque==0
    assert all(result['actual_joint_ranges_rad'][n]>.001 for n in names if not n.startswith('arm_'))
    assert all(v>.01 for v in result['passive_joint_ranges_rad'].values())
    assert abs(result['maximum_heading_error_deg'])<=20 and abs(result['final_heading_deg'])<=15
    assert abs(delta[1])<=max(.02,.2*delta[0]) and delta[0]>0
    assert abs(result['speed_cm_s']-metrics['speed_cm_s'])<1e-8
    assert abs(result['phase_base_cm_s']-100*metrics['phase_aligned_base_speed_m_s'])<1e-8
    assert abs(result['minimum_joint_margin_rad']-metrics['minimum_joint_limit_margin_rad'])<1e-8
    assert abs(result['maximum_heading_error_deg']-metrics['maximum_heading_error_deg'])<1e-8
    (OUT/('orientation_'+source.name+'.json')).write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
if __name__=='__main__':main()

"""Independent per-step candidate certification, including active joint stops."""
import json,hashlib,math,sys,csv
from pathlib import Path
import numpy as np
import mujoco as mj
from me193.shared import sample_gait,validate_gait
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'artifacts/cad_validation'

def main():
    source=ROOT/sys.argv[1]
    output_prefix=sys.argv[2] if len(sys.argv)>2 else 'lift_'
    gait=validate_gait(json.loads((source/'gait.json').read_text()))
    recorded=json.loads((source/'gait.json').read_text());metrics=json.loads((source/'metrics.json').read_text())
    behavioral_keys=('schema_version','model_id','frequency_hz','joints','trajectory')
    assert all(gait[k]==recorded[k] for k in behavioral_keys)
    fixed=['arm_l','arm_r']
    for frame in gait['trajectory']['frames']:
        assert all(frame['positions'][n]==gait['trajectory']['frames'][0]['positions'][n] for n in fixed)
    folder='cad_clearance' if gait['model_id']=='me193-cad-clearance-v4' else 'cad_bracket'
    modelpath=ROOT/'models'/folder/'robot.xml';profilepath=modelpath.parent/'profile.json'
    assert hashlib.sha256(modelpath.read_text().encode()).hexdigest()==metrics['model_sha256']
    assert hashlib.sha256(profilepath.read_bytes()).hexdigest()==metrics['profile_sha256']
    for path,digest in metrics['asset_sha256'].items():assert hashlib.sha256((modelpath.parent/path).read_bytes()).hexdigest()==digest
    profile=json.loads(profilepath.read_text());model=mj.MjModel.from_xml_path(str(modelpath));data=mj.MjData(model)
    for name,values in metrics['pad_friction'].items():model.geom_friction[model.geom(name).id]=values
    names=list(gait['joints']);jids=[model.joint(n).id for n in names];aids=[model.actuator(n).id for n in names];qids=model.jnt_qposadr[jids]
    target=sample_gait(gait,0);data.qpos[qids]=[target[n] for n in names];data.ctrl[aids]=data.qpos[qids];
    for leg in profile['legs']:
        jid=model.joint(leg+'_foot_pin').id
        data.qpos[model.jnt_qposadr[jid]]=-target[leg+'_hip']-target[leg+'_knee']
    mj.mj_forward(model,data)
    # Independent source-STL coordinates in each pad's frame (not tracker mesh arrays).
    manifest=json.loads((modelpath.parent/'manifest.json').read_text());foot_vertices={}
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
    for leg in profile['legs']:
        component=next(c for c in manifest['components'] if c['owner_link']==leg+'_pad')
        raw=(modelpath.parent/component['link_mesh']).read_bytes()
        foot_vertices[leg]=np.frombuffer(raw,dtype=dtype,offset=84)['vertices'].reshape(-1,3)
    def clearances():
        return {leg:float(np.min(vertices@data.body(leg+'_pad').xmat.reshape(3,3)[2,:]+data.body(leg+'_pad').xpos[2])) for leg,vertices in foot_vertices.items()}
    before=min(clearances().values())
    stl_initial_height_delta_m=before-metrics['initial_clearance_before_m']
    assert abs(stl_initial_height_delta_m)<8e-8
    np.testing.assert_allclose(data.geom_xmat[model.geom('ground').id].reshape(3,3)[:,2],[0,0,1],atol=1e-12)
    np.testing.assert_allclose(metrics['base_initial_translation_m'],[0,0,metrics['initial_sole_clearance_m']-before],atol=8e-8,rtol=0)
    # Match the recorded numerical initial state exactly; source-STL clearance
    # remains an independent check and observer throughout the replay.
    data.qpos[:3]+=metrics['base_initial_translation_m']
    mj.mj_forward(model,data)
    assert abs(min(clearances().values())-.003)<8e-8
    lift_observations=[]
    passive_ids=[model.joint(n).id for n in profile['passive_joints']];passive_dofs=model.jnt_dofadr[passive_ids];passive_qids=model.jnt_qposadr[passive_ids]
    sole_max={leg:0. for leg in profile['legs']};inversions={leg:0 for leg in profile['legs']};contact_counts={leg:dict(loaded=0,unloaded=0) for leg in profile['legs']};foot_rows=[];passive_constraint_steps=0
    rate=metrics['paddle_slew_rad_s']
    assert gait['metadata']['target_slew_rad_s']==rate
    actual_samples=[];passive_samples=[];max_passive_actuator_torque=0.;fallen=False
    margins=np.full(len(names),np.inf);active_stops=0;start=None;heading_previous=None;heading=0.;maxheading=0.;base=model.body('base').id;cycleend=None;cycles=0
    for _ in range(round(metrics['duration_s']/.002)):
        desired=sample_gait(gait,max(0,float(data.time)-metrics['settle_s']));target={n:target[n]+np.clip(desired[n]-target[n],-rate*.002,rate*.002) for n in names}
        data.ctrl[aids]=[target[n] for n in names]
        limits=profile['actuator']['torque_limit_nm']*np.maximum(0,1-np.abs(data.actuator_velocity[aids])/profile['actuator']['speed_limit_rad_s'])
        model.actuator_forcerange[aids,0]=-limits;model.actuator_forcerange[aids,1]=limits
        mj.mj_step(model,data);mj.mj_forward(model,data)
        margins=np.minimum(margins,np.minimum(data.qpos[qids]-model.jnt_range[jids,0],model.jnt_range[jids,1]-data.qpos[qids]))
        stop_joints={int(data.efc_id[i]) for i in range(data.nefc) if data.efc_type[i]==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)}
        active_stops+=int(bool(stop_joints.intersection(jids)));passive_constraint_steps+=int(bool(stop_joints.intersection(passive_ids)))
        for leg in profile['legs']:
            cosine=float(data.body(leg+'_pad').xmat[8]);sole_max[leg]=max(sole_max[leg],math.degrees(math.acos(np.clip(cosine,-1,1))));inversions[leg]+=int(cosine<=0)
        if data.time<metrics['settle_s']:continue
        actual_samples.append(data.qpos[qids].copy());passive_samples.append(data.qpos[passive_qids].copy())
        forces={leg:0. for leg in profile['legs']}
        for ci,c in enumerate(data.contact):
            if model.geom_bodyid[c.geom1]!=0 and model.geom_bodyid[c.geom2]!=0:continue
            force=np.zeros(6);mj.mj_contactForce(model,data,ci,force)
            for leg in forces:
                if model.geom(leg+'_foot').id in (c.geom1,c.geom2):forces[leg]+=max(0,float(force[0]))
        lift_observations.append((float(data.time),clearances(),dict(forces)))
        for leg,force in forces.items():contact_counts[leg]['loaded' if force>=.1 else 'unloaded']+=1
        if len(actual_samples)%10==0:foot_rows.append([float(data.time),*data.qpos[passive_qids],*[float(data.body(leg+'_pad').xmat[8]) for leg in profile['legs']],*forces.values()])
        max_passive_actuator_torque=max(max_passive_actuator_torque,float(np.max(np.abs(data.qfrc_actuator[passive_dofs]))))
        fallen=fallen or data.xpos[base,2]<profile['fall_height_m'] or data.xmat[base,8]<math.cos(math.radians(65))
        com=data.subtree_com[base].copy();basepos=data.xpos[base].copy()
        if start is None:start=(float(data.time),com.copy(),basepos.copy())
        yaw=math.atan2(data.xmat[base,3],data.xmat[base,0])
        if heading_previous is not None:heading+=math.atan2(math.sin(yaw-heading_previous),math.cos(yaw-heading_previous))
        heading_previous=yaw;maxheading=max(maxheading,abs(heading))
        cycle=int((data.time-start[0]+1e-9)*gait['frequency_hz'])
        if cycle>cycles:cycles=cycle;cycleend=(float(data.time),com.copy(),basepos.copy())
    independent_lift={};complete_cycles=int(math.floor((float(data.time)-metrics['settle_s']+1e-9)*gait['frequency_hz']))
    for leg in profile['legs']:
        episodes=[];begin=None;last=None
        for stamp,heights,forces in lift_observations:
            airborne=heights[leg]>=.002 and forces[leg]<.1
            if airborne and begin is None:begin=max(metrics['settle_s'],stamp-.002)
            if not airborne and begin is not None:episodes.append((begin,last));begin=None
            last=stamp
        if begin is not None:episodes.append((begin,last))
        qualifying=[(a,b) for a,b in episodes if b-a+1e-9>=.04]
        credited=sorted({int(math.floor(((a+b)/2-metrics['settle_s'])*gait['frequency_hz'])) for a,b in qualifying})
        credited=[c for c in credited if 0<=c<complete_cycles]
        independent_lift[leg]=dict(qualifying_events=len(qualifying),credited_cycles=credited,cycle_fraction=len(credited)/complete_cycles,
            maximum_clearance_m=max(h[leg] for _,h,_ in lift_observations),maximum_airborne_duration_s=max([b-a for a,b in episodes] or [0]))
        assert len(credited)/complete_cycles>=.9
        assert credited==metrics['foot_lift']['legs'][leg]['credited_cycles']
        assert len(qualifying)==metrics['foot_lift']['legs'][leg]['qualifying_events']
    elapsed=float(data.time)-start[0];delta=com-start[1]
    result=dict(model_id=gait['model_id'],gait_sha256=hashlib.sha256((source/'gait.json').read_bytes()).hexdigest(),model_sha256=metrics['model_sha256'],profile_sha256=metrics['profile_sha256'],stl_initial_height_delta_m=stl_initial_height_delta_m,initial_translation_basis='Exact recorded translation; independently verified against source STL vertices',independent_lift=independent_lift,complete_cycles=complete_cycles,initial_sole_clearance_m=.003,source=str(source.relative_to(ROOT)),duration_s=metrics['duration_s'],exact_behavior_matches_record=True,target_slew_rad_s=rate,maximum_sole_tilt_deg=sole_max,sole_inverted_steps=inversions,contact_counts=contact_counts,passive_stop_constraint_steps=passive_constraint_steps,
        actual_joint_ranges_rad=dict(zip(names,np.ptp(actual_samples,axis=0).tolist())),passive_joint_ranges_rad=dict(zip(profile['passive_joints'],np.ptp(passive_samples,axis=0).tolist())),maximum_passive_actuator_torque_Nm=max_passive_actuator_torque,fallen=bool(fallen),asset_hashes_verified=len(metrics['asset_sha256']),active_joint_limit_constraint_steps=active_stops,
        joint_margin_rad=dict(zip(names,margins.tolist())),minimum_joint_margin_rad=float(margins.min()),
        speed_cm_s=float(delta[0]/elapsed*100),forward_m=float(delta[0]),lateral_m=float(delta[1]),maximum_heading_error_deg=math.degrees(maxheading),
        final_heading_deg=math.degrees(heading),phase_base_cm_s=float((cycleend[2][0]-start[2][0])/(cycleend[0]-start[0])*100))
    assert active_stops==0 and margins.min()>.02
    assert not fallen and max_passive_actuator_torque==0
    assert all(v==0 for v in inversions.values())
    for leg in profile['legs']:
        assert abs(sole_max[leg]-metrics['foot_orientation'][leg]['maximum_sole_tilt_deg'])<1e-8
        assert contact_counts[leg]['loaded']==metrics['foot_contact'][leg]['loaded_motion_steps']
        assert contact_counts[leg]['unloaded']==metrics['foot_contact'][leg]['unloaded_motion_steps']
    assert all(result['actual_joint_ranges_rad'][n]>.001 for n in names if not n.startswith('arm_'))
    assert all(v>.01 for v in result['passive_joint_ranges_rad'].values())
    assert abs(result['maximum_heading_error_deg'])<=20 and abs(result['final_heading_deg'])<=15
    assert abs(delta[1])<=max(.02,.2*delta[0]) and delta[0]>0
    assert abs(result['speed_cm_s']-metrics['speed_cm_s'])<1e-8
    assert abs(result['phase_base_cm_s']-100*metrics['phase_aligned_base_speed_m_s'])<1e-8
    assert abs(result['minimum_joint_margin_rad']-metrics['minimum_joint_limit_margin_rad'])<1e-8
    assert abs(result['maximum_heading_error_deg']-metrics['maximum_heading_error_deg'])<1e-8
    (OUT/(output_prefix+source.name+'_certification.json')).write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    with (OUT/(output_prefix+source.name+'_feet.csv')).open('w',newline='') as f:
        writer=csv.writer(f);writer.writerow(['time_s']+[n+'_rad' for n in profile['passive_joints']]+[leg+'_down_cos' for leg in profile['legs']]+[leg+'_normal_N' for leg in profile['legs']]);writer.writerows(foot_rows)
if __name__=='__main__':main()

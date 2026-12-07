"""Independent per-foot world force and COM yaw-moment integration."""
import json,csv,math,hashlib
from pathlib import Path
import numpy as np
import mujoco as mj
from me193.shared import sample_gait
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'artifacts/cad_validation'

def main():
    folder=ROOT/'artifacts/cad_cartesian_optimization/early60_random1'
    gait=json.loads((folder/'gait.json').read_text());metrics=json.loads((folder/'metrics.json').read_text())
    profile=json.loads((ROOT/'models/cad/profile.json').read_text())
    model=mj.MjModel.from_xml_path(str(ROOT/'models/cad/robot.xml'));data=mj.MjData(model)
    for name,values in metrics['pad_friction'].items():model.geom_friction[model.geom(name).id]=values
    names=list(gait['joints']);aids=[model.actuator(n).id for n in names];qids=[model.jnt_qposadr[model.joint(n).id] for n in names]
    target=sample_gait(gait,0);data.qpos[qids]=[target[n] for n in names];data.ctrl[aids]=data.qpos[qids]
    mj.mj_forward(model,data);mj.mj_subtreeVel(model,data)
    base=model.body('base').id;mass=model.body_mass.sum();dt=model.opt.timestep;settle=5.;period=1/gait['frequency_hz']
    legs=('fl','fr','rl','rr','other');geomlegs={model.geom(leg+'_foot').id:leg for leg in legs[:-1]}
    sums={leg:np.zeros(9) for leg in legs};cycles={};rows=[];start=None;start_heading=None
    for step in range(30000):
        time=float(data.time);desired=sample_gait(gait,max(0,time-settle))
        target={n:target[n]+np.clip(desired[n]-target[n],-dt,dt) for n in names};data.ctrl[aids]=[target[n] for n in names]
        limits=profile['actuator']['torque_limit_nm']*np.maximum(0,1-np.abs(data.actuator_velocity[aids])/profile['actuator']['speed_limit_rad_s'])
        model.actuator_forcerange[aids,0]=-limits;model.actuator_forcerange[aids,1]=limits
        mj.mj_forward(model,data);mj.mj_subtreeVel(model,data)
        com=data.subtree_com[base].copy();rotation=data.xmat[base].reshape(3,3);yaw=math.atan2(rotation[1,0],rotation[0,0])
        forces={leg:np.zeros(9) for leg in legs}
        for ci,c in enumerate(data.contact):
            first_world=model.geom_bodyid[c.geom1]==0;second_world=model.geom_bodyid[c.geom2]==0
            if first_world==second_world:continue
            local=np.zeros(6);mj.mj_contactForce(model,data,ci,local)
            # Contact normal points geom1->geom2. Positive normal force acts on geom2.
            sign=1 if first_world else -1;frame=c.frame.reshape(3,3)
            force=sign*(frame.T@local[:3]);torque=sign*(frame.T@local[3:])
            moment=np.cross(c.pos-com,force)+torque
            robotgeom=c.geom2 if first_world else c.geom1;leg=geomlegs.get(robotgeom,'other')
            # World XYZ force, world yaw moment, body forward/lateral force, normal load.
            cy,sy=math.cos(yaw),math.sin(yaw)
            planar=np.array([[cy,sy],[-sy,cy]])
            localforce=planar@force[:2];lever=planar@(c.pos-com)[:2]
            forces[leg]+=np.r_[force,moment[2],localforce,max(0,local[0]),-lever[1]*localforce[0],lever[0]*localforce[1]]
        if time>=settle:
            if start is None:start=(mass*data.subtree_linvel[base].copy(),data.subtree_angmom[base].copy(),time);start_heading=yaw
            cycle=int((time-settle)/period);entry=cycles.setdefault(cycle,{leg:np.zeros(9) for leg in legs})
            for leg in legs:sums[leg]+=forces[leg]*dt;entry[leg]+=forces[leg]*dt
            if step%10==0:
                row=dict(time_s=time,heading_deg=math.degrees(yaw-start_heading))
                for leg in legs:
                    for label,value in zip(('Fx_N','Fy_N','Fz_N','yaw_Nm','forward_N','lateral_N','normal_N','longitudinal_yaw_Nm','lateral_yaw_Nm'),forces[leg]):row[leg+'_'+label]=float(value)
                rows.append(row)
        mj.mj_step(model,data);mj.mj_forward(model,data);mj.mj_subtreeVel(model,data)
    duration=float(data.time)-start[2];total=sum(sums.values());expected_dp=total[:3]+mass*model.opt.gravity*duration;actual_dp=mass*data.subtree_linvel[base]-start[0]
    actual_dh=data.subtree_angmom[base]-start[1]
    keys=('world_Fx_impulse_Ns','world_Fy_impulse_Ns','world_Fz_impulse_Ns','yaw_angular_impulse_Nms','body_forward_impulse_Ns','body_lateral_impulse_Ns','normal_impulse_Ns','longitudinal_yaw_impulse_Nms','lateral_yaw_impulse_Nms')
    report=dict(source=str(folder.relative_to(ROOT)),gait_sha256=hashlib.sha256((folder/'gait.json').read_bytes()).hexdigest(),duration_s=duration,period_s=period,initial_heading_rad=start_heading,final_heading_rad=yaw,
        sign_convention='Positive yaw is counterclockwise about world +Z; force on robot equals contact.frame.T @ localforce when robot is geom2, negated when robot geom1.',
        feet={leg:dict(zip(keys,values.tolist())) for leg,values in sums.items()},
        cycle_integrals={str(i):{leg:dict(zip(keys,v.tolist())) for leg,v in entries.items()} for i,entries in cycles.items()},
        momentum_check=dict(contact_plus_gravity_impulse_Ns=expected_dp.tolist(),actual_linear_momentum_change_Ns=actual_dp.tolist(),residual_Ns=(expected_dp-actual_dp).tolist(),
            contact_yaw_impulse_Nms=float(total[3]),actual_angular_momentum_change_z_Nms=float(actual_dh[2]),yaw_residual_Nms=float(total[3]-actual_dh[2])))
    (OUT/'yaw_force_audit.json').write_text(json.dumps(report,indent=2))
    with (OUT/'yaw_forces.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
    print(json.dumps({k:v for k,v in report.items() if k!='cycle_integrals'},indent=2))
if __name__=='__main__':main()

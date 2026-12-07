"""Independent contact/actuator audit; does not modify models or gaits."""
import json,math,csv
from pathlib import Path
import numpy as np
import mujoco as mj
from me193.shared import sample_gait

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'artifacts/cad_validation'
profile=json.loads((ROOT/'models/cad/profile.json').read_text())

def trial(label,record,static=False):
    model=mj.MjModel.from_xml_path(str(ROOT/'models/cad/robot.xml'));data=mj.MjData(model)
    gait=record['gait'];names=list(gait['joints']);ids=[model.joint(n).id for n in names]
    qi=model.jnt_qposadr[ids];ai=np.array([model.actuator(n).id for n in names])
    for name,values in record['metrics']['pad_friction'].items():model.geom_friction[model.geom(name).id]=values
    target=sample_gait(gait,0);initial=dict(target)
    data.qpos[qi]=[target[n] for n in names];data.ctrl[ai]=data.qpos[qi]
    mj.mj_forward(model,data)
    feet={leg:model.geom(name).id for leg,name in profile['foot_geoms'].items()}
    stall=profile['actuator']['torque_limit_nm'];speed=profile['actuator']['speed_limit_rad_s']
    rows=[];start=None;base_start=None
    for step in range(15000):
        time=float(data.time);desired=initial if static else sample_gait(gait,max(0,time-3))
        target={n:target[n]+np.clip(desired[n]-target[n],-.002,.002) for n in names}
        data.ctrl[ai]=[target[n] for n in names]
        limits=stall*np.maximum(0,1-np.abs(data.actuator_velocity[ai])/speed)
        model.actuator_forcerange[ai,0]=-limits;model.actuator_forcerange[ai,1]=limits
        mj.mj_step(model,data);mj.mj_forward(model,data)
        if step==1499:start=data.subtree_com[model.body('base').id].copy();base_start=data.body('base').xpos.copy()
        if step%10:continue
        forces={leg:0. for leg in feet}
        for index,c in enumerate(data.contact):
            if model.geom_bodyid[c.geom1]!=0 and model.geom_bodyid[c.geom2]!=0:continue
            force=np.zeros(6);mj.mj_contactForce(model,data,index,force)
            for leg,gid in feet.items():
                if gid in (c.geom1,c.geom2):forces[leg]+=max(0,force[0])
        row=dict(time_s=float(data.time),base_x_m=float(data.body('base').xpos[0]),base_z_m=float(data.body('base').xpos[2]))
        for leg in feet:
            gid=feet[leg];mesh=model.geom_dataid[gid];a=model.mesh_vertadr[mesh];n=model.mesh_vertnum[mesh]
            points=model.mesh_vert[a:a+n]@data.geom_xmat[gid].reshape(3,3).T+data.geom_xpos[gid]
            row[leg+'_min_z_m']=float(points[:,2].min());row[leg+'_load_N']=forces[leg]
            phase=((max(0,time-3)*gait['frequency_hz'])+(.5 if leg=='fr' and gait['metadata']['mode']=='alternating' else 0))%1
            row[leg+'_stance']=int(phase<gait['metadata']['duty_factor'])
        for n,j,a in zip(names,qi,ai):
            row[n+'_error_rad']=float(data.qpos[j]-target[n]);row[n+'_saturated']=int(abs(data.actuator_force[a])>=.98*max(1e-9,limits[list(ai).index(a)]))
        rows.append(row)
    with (OUT/(label+'.csv')).open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    measured=[r for r in rows if r['time_s']>=3]
    result=dict(source=label,static=static,base_displacement_m=float(data.body('base').xpos[0]-base_start[0]),com_displacement_m=float(data.subtree_com[model.body('base').id][0]-start[0]))
    for leg in feet:
        result[leg]={}
        for phase in (0,1):
            selected=[r for r in measured if r[leg+'_stance']==phase]
            if selected:result[leg]['stance' if phase else 'recovery']=dict(mean_load_N=float(np.mean([r[leg+'_load_N'] for r in selected])),contact_fraction=float(np.mean([r[leg+'_load_N']>.1 for r in selected])),mean_min_height_m=float(np.mean([r[leg+'_min_z_m'] for r in selected])))
    result['joints']={n:dict(rms_error_rad=float(np.sqrt(np.mean([r[n+'_error_rad']**2 for r in measured]))),saturation_fraction=float(np.mean([r[n+'_saturated'] for r in measured]))) for n in names}
    (OUT/(label+'.json')).write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
    return result

if __name__=='__main__':
    record=json.loads((ROOT/'artifacts/cad_cartesian/tucked_1.json').read_text())
    trial('tucked_1_active',record)
    trial('tucked_1_static',record,True)
    record=json.loads((ROOT/'artifacts/cad_cartesian/tucked_2.json').read_text())
    trial('tucked_2_backward',record)

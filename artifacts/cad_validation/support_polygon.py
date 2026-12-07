"""Static support geometry audit; candidate poses are not optimized gaits."""
import json,math
from pathlib import Path
import numpy as np
import mujoco as mj
from me193.cad.kinematics import fk,ik
from me193.shared import sample_gait
ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'artifacts/cad_validation'
profile=json.loads((ROOT/'models/cad/profile.json').read_text())

def hull(points):
    points=sorted(set(map(tuple,points)))
    def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    if len(points)<3:return points
    lower=[];upper=[]
    for p in points:
        while len(lower)>=2 and cross(lower[-2],lower[-1],p)<=0:lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper)>=2 and cross(upper[-2],upper[-1],p)<=0:upper.pop()
        upper.append(p)
    return lower[:-1]+upper[:-1]

def margin(points,com):
    poly=np.array(hull(points))
    if len(poly)<3:return None
    edges=np.roll(poly,-1,axis=0)-poly;delta=com-poly
    return float(np.min((edges[:,0]*delta[:,1]-edges[:,1]*delta[:,0])/np.linalg.norm(edges,axis=1)))

def assess(label,pose,settle=True):
    model=mj.MjModel.from_xml_path(str(ROOT/'models/cad/robot.xml'));data=mj.MjData(model)
    names=list(pose);aids=[model.actuator(n).id for n in names];qids=[model.jnt_qposadr[model.joint(n).id] for n in names]
    data.qpos[qids]=[pose[n] for n in names];data.ctrl[aids]=data.qpos[qids];mj.mj_forward(model,data)
    def snapshot():
        com=data.subtree_com[model.body('base').id].copy();feet={leg:data.site(leg+'_toe').xpos.copy() for leg in ('fl','fr','rl','rr')}
        points={leg:[] for leg in feet}
        for contact in data.contact:
            for leg in feet:
                gid=model.geom(leg+'_foot').id
                if gid in (contact.geom1,contact.geom2) and (model.geom_bodyid[contact.geom1]==0 or model.geom_bodyid[contact.geom2]==0):points[leg].append(contact.pos[:2].tolist())
        return dict(com_m=com.tolist(),feet_m={k:v.tolist() for k,v in feet.items()},
            toe_triangle_margin_m={lift:margin([v[:2] for leg,v in feet.items() if leg!=lift],com[:2]) for lift in ('fl','fr')},
            actual_contact_polygon_margin_m={lift:margin([p for leg,values in points.items() if leg!=lift for p in values],com[:2]) for lift in ('fl','fr')},
            contacts_per_foot={k:len(v) for k,v in points.items()},base_height_m=float(data.body('base').xpos[2]))
    initial=snapshot()
    if settle:
        for _ in range(2500):
            limits=profile['actuator']['torque_limit_nm']*np.maximum(0,1-np.abs(data.actuator_velocity[aids])/profile['actuator']['speed_limit_rad_s'])
            model.actuator_forcerange[aids,0]=-limits;model.actuator_forcerange[aids,1]=limits
            mj.mj_step(model,data);mj.mj_forward(model,data)
    return dict(label=label,pose_rad=pose,initial=initial,settled=snapshot())

if __name__=='__main__':
    gait=json.loads((ROOT/'artifacts/cad_cartesian/tucked_1.json').read_text())['gait'];pose=sample_gait(gait,0)
    results=[assess('neutral',{n:0. for n in pose}),assess('tucked_front_current',pose)]
    rejected=[]
    for x in (-.2,-.15,-.1,-.05,0.,.05):
        for z in (-.12,-.15,-.18):
            candidate=dict(pose)
            try:
                for leg in ('rl','rr'):
                    target=fk(profile,leg);target[0]=x;target[2]=z
                    q=ik(profile,leg,target)
                    candidate[leg+'_hip'],candidate[leg+'_knee']=map(float,q)
            except ValueError as exc:rejected.append(dict(x=x,z=z,error=str(exc)));continue
            result=assess(f'rear_x{x}_z{z}',candidate);results.append(result)
            print(result['label'],result['settled']['toe_triangle_margin_m'],result['settled']['actual_contact_polygon_margin_m'],flush=True)
    output=dict(note='Positive margin means COM projection inside polygon; static necessary condition, not dynamic balance proof. Toe triangles approximate point feet; actual contact hull uses current contact positions.',results=results,rejected=rejected)
    (OUT/'support_polygon.json').write_text(json.dumps(output,indent=2))
    print('complete',len(results),'rejected',len(rejected),flush=True)

"""Read-only contact and COM diagnostics; these are not hardware stability proofs."""
import math
import numpy as np


def convex_hull(points):
    points=sorted(set(map(tuple,np.asarray(points,dtype=float).reshape(-1,2))))
    if len(points)<3:return np.asarray(points,dtype=float).reshape(-1,2)
    def cross(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    low=[];high=[]
    for p in points:
        while len(low)>1 and cross(low[-2],low[-1],p)<=0:low.pop()
        low.append(p)
    for p in reversed(points):
        while len(high)>1 and cross(high[-2],high[-1],p)<=0:high.pop()
        high.append(p)
    return np.asarray(low[:-1]+high[:-1])


def polygon_margin(point,hull):
    """Signed inward edge distance; undefined for point/line support."""
    if len(hull)<3:return None
    edge=np.roll(hull,-1,axis=0)-hull;offset=np.asarray(point)-hull
    return float(np.min((edge[:,0]*offset[:,1]-edge[:,1]*offset[:,0])/np.linalg.norm(edge,axis=1)))


class StabilityObserver:
    def __init__(self,settle_s=5.,record_path=None,load_threshold_N=.1):
        self.settle=float(settle_s);self.threshold=float(load_threshold_N)
        if not math.isfinite(self.settle) or self.settle<0 or not math.isfinite(self.threshold) or self.threshold<=0:
            raise ValueError('Finite nonnegative settle time and positive load threshold required')
        self.record_path=record_path;self.bound=False;self.max_roll=0.;self.max_pitch=0.

    def _bind(self,model,data):
        import mujoco
        self.base=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'base')
        self.ground=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'ground')
        if self.base<0 or self.ground<0:raise ValueError('Named base and ground required')
        normal=data.geom_xmat[self.ground].reshape(3,3)[:,2]
        if not np.allclose(normal,[0,0,1],atol=1e-8):raise ValueError('Support observer currently requires horizontal ground')
        self.foot_geoms={mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,leg+'_foot'):leg for leg in ('fl','fr','rl','rr')}
        if min(self.foot_geoms)<0:raise ValueError('Four named foot geoms required')
        self.robot_bodies=[]
        for bid in range(model.nbody):
            ancestor=bid
            while ancestor and ancestor!=self.base:ancestor=int(model.body_parentid[ancestor])
            if ancestor==self.base:self.robot_bodies.append(bid)
        self.mass=float(np.sum(model.body_mass[self.robot_bodies]))
        self.rows=[];self.previous_time=None;self.previous_com=None;self.origin=None
        self.path=0.;self.max_excursion=0.;self.max_com_error=0.;self.max_penetration=0.
        self.dimensions=set();self.nonfoot_steps=0;self.loaded_steps={leg:0 for leg in self.foot_geoms.values()}
        self.bound=True

    def step(self,model,data):
        import mujoco
        t=float(data.time)
        if t<self.settle:return
        if not self.bound:self._bind(model,data)
        if self.previous_time is not None and t<=self.previous_time:raise ValueError('Observe each increasing physics step once')
        self.previous_time=t
        rotation=data.xmat[self.base].reshape(3,3)
        roll=math.atan2(rotation[2,1],rotation[2,2]);pitch=math.asin(float(np.clip(-rotation[2,0],-1.,1.)))
        self.max_roll=max(self.max_roll,abs(roll));self.max_pitch=max(self.max_pitch,abs(pitch))
        com=np.array(data.subtree_com[self.base]);weighted=np.sum(model.body_mass[self.robot_bodies,None]*data.xipos[self.robot_bodies],axis=0)/self.mass
        self.max_com_error=max(self.max_com_error,float(np.linalg.norm(weighted-com)))
        if self.origin is None:self.origin=com.copy()
        if self.previous_com is not None:self.path+=float(np.linalg.norm(com[:2]-self.previous_com[:2]))
        self.previous_com=com.copy();excursion=float(np.linalg.norm(com[:2]-self.origin[:2]));self.max_excursion=max(self.max_excursion,excursion)
        loads={leg:0. for leg in self.loaded_steps};points=[];force=np.zeros(3);moment=np.zeros(3);nonfoot=False
        origin=np.array(data.geom_xpos[self.ground])
        for ci in range(data.ncon):
            contact=data.contact[ci];pair=(int(contact.geom1),int(contact.geom2))
            if self.ground not in pair:continue
            other=pair[1] if pair[0]==self.ground else pair[0]
            if int(model.geom_bodyid[other]) not in self.robot_bodies:continue
            wrench=np.zeros(6);mujoco.mj_contactForce(model,data,ci,wrench)
            if wrench[0]<=1e-6:continue
            self.dimensions.add(int(contact.dim));self.max_penetration=max(self.max_penetration,max(0.,-float(contact.dist)))
            rotation=np.asarray(contact.frame).reshape(3,3).T
            sign=1. if pair[1]==other else -1.
            f=sign*(rotation@wrench[:3]);tau=sign*(rotation@wrench[3:])
            force+=f;moment+=np.cross(np.asarray(contact.pos)-origin,f)+tau
            if other in self.foot_geoms:
                leg=self.foot_geoms[other];loads[leg]+=max(0.,float(f[2]));points.append((leg,np.asarray(contact.pos)[:2].copy()))
            else:nonfoot=True
        loaded={leg for leg,v in loads.items() if v>=self.threshold}
        for leg in loaded:self.loaded_steps[leg]+=1
        self.nonfoot_steps+=int(nonfoot)
        hull=convex_hull([p for leg,p in points if leg in loaded])
        com_margin=polygon_margin(com[:2],hull)
        cop=origin[:2]+np.array([-moment[1],moment[0]])/force[2] if force[2]>=self.threshold else None
        cop_margin=polygon_margin(cop,hull) if cop is not None else None
        self.rows.append(dict(time_s=t,com_x_m=float(com[0]),com_y_m=float(com[1]),com_z_m=float(com[2]),
            excursion_m=excursion,loaded_feet=len(loaded),support_vertices=len(hull),
            com_support_margin_m=com_margin,cop_support_margin_m=cop_margin,
            cop_x_m=None if cop is None else float(cop[0]),cop_y_m=None if cop is None else float(cop[1]),
            ground_vertical_force_N=float(force[2]),nonfoot_ground_contact=nonfoot))

    def finish(self):
        if not self.bound:return dict(samples=0,max_com_excursion_m=None)
        count=len(self.rows)
        if self.record_path:
            import csv
            from pathlib import Path
            path=Path(self.record_path);path.parent.mkdir(parents=True,exist_ok=True)
            with path.open('w',newline='',encoding='utf-8') as stream:
                writer=csv.DictWriter(stream,fieldnames=list(self.rows[0]));writer.writeheader()
                next_t=self.settle
                for row in self.rows:
                    if row['time_s']+1e-9>=next_t:writer.writerow(row);next_t=row['time_s']+.02
        def margins(key):
            values=[r[key] for r in self.rows if r[key] is not None]
            return dict(valid_samples=len(values),minimum_m=min(values) if values else None,
                outside_fraction=sum(v<0 for v in values)/len(values) if values else None)
        return dict(samples=count,robot_mass_kg=self.mass,maximum_mass_weighted_com_error_m=self.max_com_error,
            centroid_planar_path_length_m=self.path,max_com_excursion_m=self.max_excursion,
            maximum_abs_roll_deg=math.degrees(self.max_roll),maximum_abs_pitch_deg=math.degrees(self.max_pitch),
            com_support=margins('com_support_margin_m'),cop_support=margins('cop_support_margin_m'),
            degenerate_support_fraction=sum(r['support_vertices']<3 for r in self.rows)/count if count else None,
            no_loaded_foot_fraction=sum(r['loaded_feet']==0 for r in self.rows)/count if count else None,
            loaded_foot_fractions={leg:v/count if count else None for leg,v in self.loaded_steps.items()},
            nonfoot_ground_contact_steps=self.nonfoot_steps,contact_dimensions=sorted(self.dimensions),
            maximum_contact_penetration_m=self.max_penetration,load_threshold_N=self.threshold,
            interpretation='Actual loaded foot-contact convex hull on horizontal ground. COM margin is quasi-static only; negative values do not prove dynamic failure. COP is ground-wrench intersection, not a hardware stability guarantee. Path includes gait oscillation at physics-step resolution.')

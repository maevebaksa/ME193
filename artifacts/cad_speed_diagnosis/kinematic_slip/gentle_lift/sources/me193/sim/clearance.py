"""Observe real foot-mesh clearance and continuous unloaded lift episodes."""
import math
import numpy as np


class FootLiftTracker:
    def __init__(self,model,data,profile,period_s,settle_s,clearance_m=.002,force_N=.1,min_duration_s=.04):
        import mujoco
        self.model=model;self.data=data;self.period=float(period_s);self.settle=float(settle_s)
        self.clearance=float(clearance_m);self.force=float(force_N);self.min_duration=float(min_duration_s)
        self.dt=float(model.opt.timestep);self.last_time=self.settle;self.meshes={};self.states={};self.last={};self.observed=False
        ground=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,'ground')
        if ground<0 or model.geom_type[ground]!=mujoco.mjtGeom.mjGEOM_PLANE:
            raise ValueError('Lift verification requires the named ground plane')
        self.ground=ground
        for leg,name in profile['foot_geoms'].items():
            geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,name)
            if geom<0 or model.geom_type[geom]!=mujoco.mjtGeom.mjGEOM_MESH:
                raise ValueError('Lift verification requires actual foot collision meshes')
            mesh=int(model.geom_dataid[geom]);start=int(model.mesh_vertadr[mesh]);count=int(model.mesh_vertnum[mesh])
            self.meshes[leg]=(geom,np.array(model.mesh_vert[start:start+count],dtype=float))
            self.states[leg]=dict(minimum_clearance_m=float('inf'),maximum_clearance_m=-float('inf'),
                airborne_time_s=0.,active=None,episodes=[])

    def clearances(self):
        plane_normal=self.data.geom_xmat[self.ground].reshape(3,3)[:,2]
        plane_origin=self.data.geom_xpos[self.ground]
        result={}
        for leg,(geom,vertices) in self.meshes.items():
            rotation=self.data.geom_xmat[geom].reshape(3,3)
            result[leg]=float(np.min(vertices@(rotation.T@plane_normal))+
                np.dot(self.data.geom_xpos[geom]-plane_origin,plane_normal))
        return result

    def _close(self,state,end):
        event=state['active']
        if event is None:return
        event['end_s']=float(end);event['duration_s']=max(0.,float(end-event['start_s']))
        event['cycle']=int(math.floor(((event['start_s']+end)/2-self.settle)/self.period))
        event['qualifying']=event['duration_s']+1e-9>=self.min_duration
        state['episodes'].append(event);state['active']=None

    def update(self,time_s,normal_forces):
        time_s=float(time_s)
        if time_s<self.settle:return
        interval=time_s-self.last_time
        if self.observed and abs(interval-self.dt)>1e-8:
            raise ValueError('Lift observation requires exactly one sample per physics step')
        if not self.observed and not -1e-9<=interval<=self.dt+1e-8:
            raise ValueError('Lift observation must start at settling boundary')
        self.observed=True
        start=max(self.settle,time_s-self.dt);heights=self.clearances()
        for leg,height in heights.items():
            force=float(normal_forces[leg]);airborne=height>=self.clearance and force<self.force
            state=self.states[leg];state['minimum_clearance_m']=min(state['minimum_clearance_m'],height)
            state['maximum_clearance_m']=max(state['maximum_clearance_m'],height)
            if airborne:
                state['airborne_time_s']+=max(0.,time_s-start)
                if state['active'] is None:state['active']=dict(start_s=start,peak_clearance_m=height)
                else:state['active']['peak_clearance_m']=max(state['active']['peak_clearance_m'],height)
            else:self._close(state,self.last_time)
            self.last[leg]=dict(clearance_m=height,normal_force_N=force,airborne=airborne)
        self.last_time=time_s

    def finish(self):
        cycles=max(0,int(math.floor((self.last_time-self.settle+1e-9)/self.period)));legs={}
        for leg,state in self.states.items():
            self._close(state,self.last_time)
            qualified=[e for e in state['episodes'] if e['qualifying']]
            credited=sorted({e['cycle'] for e in qualified if 0<=e['cycle']<cycles})
            legs[leg]=dict(minimum_clearance_m=state['minimum_clearance_m'],maximum_clearance_m=state['maximum_clearance_m'],
                airborne_time_s=state['airborne_time_s'],maximum_airborne_duration_s=max([e['duration_s'] for e in state['episodes']] or [0.]),
                qualifying_events=len(qualified),complete_cycles_with_lift=len(credited),credited_cycles=credited,
                cycle_fraction=len(credited)/cycles if cycles else 0.,episodes=state['episodes'])
        return dict(clearance_threshold_m=self.clearance,unloaded_threshold_N=self.force,minimum_duration_s=self.min_duration,
            required_cycle_fraction=.9,complete_cycles=cycles,cycle_credit='Continuous episode midpoint; trailing incomplete cycles excluded',
            measurement='Minimum signed distance of every compiled foot collision-mesh vertex to the ground plane, plus actual contact normal force',
            legs=legs,all_feet_lift=bool(cycles and len(legs)==4 and all(s['cycle_fraction']>=.9 for s in legs.values())))

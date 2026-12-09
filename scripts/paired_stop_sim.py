"""Paired hinge-stop study with toe-contact metrics; no hardware access.

This model can reproduce floor-induced tipping, not the user's bracket/rubber
mechanical latch. CAD hulls, ideal stops and estimated friction remain hypotheses.
"""
import argparse
import csv
import json
import hashlib
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
import numpy as np
import mujoco
from me193.shared import sample_gait,validate_gait
from me193.leg_coordinates import MODEL_ID
from me193.robot.trajectory_transition import slew_foot_targets
from me193.sim.timed_reference import TimedReference
from me193.robot.standing import standing_pose

LEGS=('fl','fr','rl','rr')


def wrap(x):return (x+math.pi)%(2*math.pi)-math.pi


def to_cad(profile,q):
    result={n:q.get(n,0.) for n in ('arm_l','arm_r')}
    for leg in LEGS:
        a=profile['legs'][leg];u=a['knee_vector_m'];v=a['toe_vector_m']
        alpha=math.atan2(u[2],u[0]);beta=math.atan2(v[2],v[0])
        side=1 if leg.startswith('f') else -1
        desired=-q[leg+'_hip'] if side==1 else -math.pi+q[leg+'_hip']
        result[leg+'_hip']=wrap(alpha-desired)
        result[leg+'_knee']=wrap(beta-alpha+side*q[leg+'_knee'])
    return result


def contact_mu(local_point,mode,sole_z,half_length,mu_high,mu_low,trim_m):
    if mode=='full':return mu_high
    if mode not in ('sole','trimmed'):raise ValueError('Unknown pad mode')
    inset=trim_m if mode=='trimmed' else 0.
    # Both leading/trailing ends are trimmed: anatomical front reverses with travel.
    return mu_high if local_point[2]<=sole_z+.002 and abs(local_point[0])<=half_length-inset else mu_low


def rebuild_contact_constraints(model,data):
    mujoco.mj_makeConstraint(model,data)
    if hasattr(mujoco,'mj_island'):mujoco.mj_island(model,data)
    mujoco.mj_projectConstraint(model,data)
    mujoco.mj_referenceConstraint(model,data)


def configure_stiff_stops(tree,timestep=.0005,stop_timeconst=None):
    if type(timestep) not in (int,float) or not math.isfinite(timestep) or not .00005<=timestep<=.001:
        raise ValueError('Timestep must be finite in 0.00005..0.001 seconds')
    if not math.isclose(.02/timestep,round(.02/timestep),abs_tol=1e-9):
        raise ValueError('20ms controller period must contain whole physics steps')
    stop_timeconst=2*timestep if stop_timeconst is None else stop_timeconst
    if type(stop_timeconst) not in (int,float) or not math.isfinite(stop_timeconst) or stop_timeconst<2*timestep:
        raise ValueError('Stop time constant must be at least two physics steps')
    option=tree.find('option')
    if option is None:option=ET.SubElement(tree,'option')
    option.set('timestep',str(timestep));option.set('iterations','150');option.set('tolerance','1e-10')
    option.set('integrator','implicitfast')
    names=[]
    for joint in tree.findall('.//joint'):
        if joint.get('name','').endswith('_foot_pin'):
            joint.set('solreflimit',f'{stop_timeconst} 1')
            joint.set('solimplimit','.9999 .9999 .001 .5 2')
            joint.set('margin',str(math.radians(.25)))
            names.append(joint.get('name'))
    if not names:raise ValueError('No passive foot pins in model')
    return dict(timestep_s=timestep,stop_timeconst_s=stop_timeconst,impedance=.9999,
                activation_margin_deg=.25,iterations=150,tolerance=1e-10,
                method='Stiff unilateral MuJoCo joint constraints; no qpos/qvel clamping. Margin activates 0.25 degree inside each declared endpoint.')


def classify_edge_contact(normal_force, signed_pitch_deg, front_fraction, rear_fraction):
    """Positive pitch lowers foot-local +X (nominal robot-forward) edge."""
    loaded = normal_force >= 1.
    toe = loaded and signed_pitch_deg > 10. and front_fraction >= .8
    heel = loaded and signed_pitch_deg < -10. and rear_fraction >= .8
    return toe, toe or heel


class EpisodeCounter:
    def __init__(self):
        self.total = 0.; self.current = 0.; self.longest = 0.; self.first = None
        self.sustained_count = 0; self._credited = False; self._start = None
    def update(self, active, time_s, dt):
        if active:
            if self.current == 0: self._start = time_s-dt
            self.current += dt; self.total += dt; self.longest = max(self.longest, self.current)
            if self.current + 1e-9 >= .1 and not self._credited:
                self.sustained_count += 1; self._credited = True
                if self.first is None: self.first = self._start
        else:
            self.current = 0.; self._credited = False; self._start = None
    def result(self):
        return dict(total_time_s=self.total, longest_episode_s=self.longest,
                    sustained_events=self.sustained_count, first_sustained_event_start_s=self.first)


def run_trial(gait,pad_mode='full',duration=30.,scale=.25,settle=3.,record_dir=None,video=False,
              mu_high=1.2,mu_low=.25,trim_m=.004,damping=.001,initial_pitch_deg=0.,reference_mode='previous_reference',joint_limit_mode='cad',
              push_N=0.,push_start_s=5.,push_duration_s=.5,foot_variant=None,reference_hardware_pose=None,timestep=.0005,stop_timeconst=None):
    wall=time.monotonic();gait=validate_gait(gait)
    if gait['model_id']!=MODEL_ID:raise ValueError('Requires outward-v2 hardware gait')
    if pad_mode not in ('full','sole','trimmed'):raise ValueError('Unknown pad mode')
    if not 0<scale<=1 or not duration>settle>=0:raise ValueError('Invalid timing')
    if not all(math.isfinite(v) and v>=0 for v in (mu_high,mu_low,trim_m,damping)):raise ValueError('Invalid contact parameters')
    if not math.isfinite(initial_pitch_deg):raise ValueError('Invalid initial foot pitch')
    if not math.isfinite(push_N) or not math.isfinite(push_start_s) or push_start_s<0 or not math.isfinite(push_duration_s) or push_duration_s<=0:raise ValueError('Invalid artificial push')
    model_path=ROOT/'models/cad_mass_v5/robot.xml'
    profile=json.loads(model_path.with_name('profile.json').read_text())
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    tree=ET.fromstring(model_path.read_text());compiler=tree.find('compiler');directory=compiler.get('meshdir','')
    for asset in tree.findall('asset/mesh'):
        asset.set('file',str((model_path.parent/directory/asset.get('file')).resolve()))
    compiler.attrib.pop('meshdir',None)
    from scripts.foot_design_variants import apply_variant
    if reference_hardware_pose is None:
        reference_hardware_pose=standing_pose(config)
    if foot_variant is None:foot_variant=dict(id='hard60',hinge_offsets_deg=[-30.,30.])
    variant_info=apply_variant(tree,profile,foot_variant,reference_hardware_pose)
    stop_settings=configure_stiff_stops(tree,timestep,stop_timeconst)
    model=mujoco.MjModel.from_xml_string(ET.tostring(tree,encoding='unicode'));data=mujoco.MjData(model)
    names=list(gait['joints']);jids=np.array([model.joint(n).id for n in names]);qids=model.jnt_qposadr[jids];vids=model.jnt_dofadr[jids]
    aids=np.array([model.actuator(n).id for n in names]);base=model.body('base').id
    if joint_limit_mode not in ('cad','electrical'):raise ValueError('Unknown joint limit hypothesis')
    if joint_limit_mode=='electrical':
        # Explicit sensitivity hypothesis ONLY. Does not remove foot pin stops,
        # prove bracket clearance, or change any deployed configuration.
        zero=to_cad(profile,{n:0. for n in names})
        for n,jid,aid in zip(names,jids,aids):
            side=-1 if n.startswith(('rl_','rr_')) else 1
            endpoints=sorted(zero[n]+side*config['joints'][n][field] for field in ('min_rad','max_rad'))
            model.jnt_range[jid]=endpoints;model.actuator_ctrlrange[aid]=endpoints
    root_q=int(model.jnt_qposadr[model.joint('root').id]);ground=model.geom('ground').id
    target=sample_gait(gait,0);cad=to_cad(profile,target)
    for f in gait['trajectory']['frames']:
        cq=to_cad(profile,f['positions'])
        for n,jid in zip(names,jids):
            if model.jnt_limited[jid] and not model.jnt_range[jid,0]-1e-8<=cq[n]<=model.jnt_range[jid,1]+1e-8:
                raise ValueError('CAD joint limit violated: '+n)
    for n,qid,aid in zip(names,qids,aids):data.qpos[qid]=cad[n];data.ctrl[aid]=cad[n]
    reference=TimedReference([cad[n] for n in names],mode=reference_mode)
    foot={};foot_geom={}
    for leg in LEGS:
        jid=model.joint(leg+'_foot_pin').id;bid=model.body(leg+'_pad').id;gid=model.geom(leg+'_foot').id
        qid=int(model.jnt_qposadr[jid]);vid=int(model.jnt_dofadr[jid]);pin=wrap(-cad[leg+'_hip']-cad[leg+'_knee'])
        if not model.jnt_range[jid,0]<=pin<=model.jnt_range[jid,1]:raise ValueError('Initial sole-down exceeds foot stop: '+leg)
        angle=pin+math.radians(initial_pitch_deg)
        if not model.jnt_range[jid,0]<=angle<=model.jnt_range[jid,1]:raise ValueError('Perturbed foot pose exceeds CAD stop: '+leg)
        data.qpos[qid]=angle;model.dof_damping[vid]=damping
        mesh=int(model.geom_dataid[gid]);start=int(model.mesh_vertadr[mesh]);count=int(model.mesh_vertnum[mesh])
        vertices=np.array(model.mesh_vert[start:start+count],dtype=float)
        foot[leg]=dict(jid=jid,bid=bid,gid=gid,qid=qid,vid=vid,vertices=vertices)
        foot_geom[gid]=leg
    stop_stats={leg:dict(minimum_pin_angle_deg=math.degrees(float(data.qpos[f['qid']])),maximum_pin_angle_deg=math.degrees(float(data.qpos[f['qid']])),max_overtravel_deg=0.,peak_limit_torque_nm=0.,limit_impulse_Nm_s=0.,near_stop_time_s=0.,range_deg=np.degrees(model.jnt_range[f['jid']]).tolist()) for leg,f in foot.items()}
    pin_to_leg={f['jid']:leg for leg,f in foot.items()}
    mujoco.mj_forward(model,data)
    minimum=min(float((f['vertices']@data.geom_xmat[f['gid']].reshape(3,3).T+data.geom_xpos[f['gid']])[:,2].min()) for f in foot.values())
    data.qpos[root_q+2]+=.002-minimum;mujoco.mj_forward(model,data)
    for f in foot.values():
        world=f['vertices']@data.geom_xmat[f['gid']].reshape(3,3).T+data.geom_xpos[f['gid']]
        local=(world-data.xpos[f['bid']])@data.xmat[f['bid']].reshape(3,3)
        f['half_length']=float(max(abs(local[:,0])));f['sole_z']=float(local[:,2].min())
        bottom=local[local[:,2]<=f['sole_z']+.0005]
        f['front_bottom']=bottom[bottom[:,0]>=.7*f['half_length']]
        f['rear_bottom']=bottom[bottom[:,0]<=-.7*f['half_length']]
        if not len(f['front_bottom']) or not len(f['rear_bottom']):raise ValueError('Missing front/rear sole sample vertices')
    if any(trim_m>=f['half_length'] for f in foot.values()):raise ValueError('Trim removes entire pad')
    initial_state=dict(qpos=data.qpos.tolist(),qvel=data.qvel.tolist(),ctrl=data.ctrl.tolist())
    initial_state['sha256']=hashlib.sha256(json.dumps(initial_state,sort_keys=True,separators=(',',':')).encode()).hexdigest()
    dt=float(model.opt.timestep);control_dt=.02
    stall=profile['actuator']['torque_limit_nm'];speed=profile['actuator']['speed_limit_rad_s']
    rate=gait.get('metadata',{}).get('target_slew_rad_s',5.)*scale
    next_control=next_log=next_video=0.;rows=[];start=end=None;start_yaw=0.;fallen=False
    peak_tilt=tracking_peak=util_peak=0.;tracking_sum=0.;samples=0
    loaded_times={str(k):0. for k in (30,60,80)};peak_loaded=0.;longest=0.;episodes={l:0. for l in LEGS}
    perleg={l:dict(loaded_tilt_peak_deg=0.,loaded_tip_s=0.,max_passive_actuator_torque_Nm=0.,minimum_stop_margin_deg=180.,near_stop_time_s=0.) for l in LEGS}
    path=Path(record_dir) if record_dir else None
    if path:path.mkdir(parents=True,exist_ok=True)
    toe_rows=[]
    toe_stats={leg:dict(toe=EpisodeCounter(),upright_toe=EpisodeCounter(),either_edge=EpisodeCounter(),max_loaded_pitch_deg=-180.,min_loaded_pitch_deg=180.,max_loaded_tilt_deg=0.,max_forward_force_fraction=0.) for leg in LEGS}
    renderer=writer=None
    snapshots=set()
    if video:
        if path is None:raise ValueError('Video requires record_dir')
        import imageio.v2 as imageio
        renderer=mujoco.Renderer(model,height=480,width=720)
        writer=imageio.get_writer(str(path/'gait.mp4'),fps=20,codec='libx264',quality=7)
        camera=mujoco.MjvCamera();camera.azimuth=135;camera.elevation=-20;camera.distance=1.05
    try:
        for _ in range(math.ceil(duration/dt)):
            t=float(data.time)
            if t+1e-10>=next_control:
                desired=sample_gait(gait,max(0.,t-settle)*scale)
                target=slew_foot_targets(config,target,desired,control_dt,rate)
                cad=to_cad(profile,target)
                reference.command([cad[n] for n in names],t,control_dt,data.qpos[qids])
                next_control+=control_dt
            data.ctrl[aids]=reference.value(t)
            data.xfrc_applied[base,0]=push_N if push_start_s<=t<push_start_s+push_duration_s else 0.
            limits=stall*np.maximum(0.,1.-np.abs(data.qvel[vids])/speed)
            model.actuator_forcerange[aids,0]=-limits;model.actuator_forcerange[aids,1]=limits
            mujoco.mj_step1(model,data)
            # mj_step1 creates constraints. Rebuild them after changing friction;
            # modifying contact.friction alone would not update pyramidal Jacobians.
            changed=False
            for c in data.contact:
                gid=int(c.geom1) if int(c.geom1) in foot_geom and int(c.geom2)==ground else (int(c.geom2) if int(c.geom2) in foot_geom and int(c.geom1)==ground else None)
                if gid is None:continue
                f=foot[foot_geom[gid]];local=(c.pos-data.xpos[f['bid']])@data.xmat[f['bid']].reshape(3,3)
                mu=contact_mu(local,pad_mode,f['sole_z'],f['half_length'],mu_high,mu_low,trim_m)
                c.friction[:2]=mu;changed=True
            if changed:
                rebuild_contact_constraints(model,data)
            mujoco.mj_step2(model,data)
            # Every physics step, including settling and impacts. No state correction.
            for leg,f in foot.items():
                angle=float(data.qpos[f['qid']]);lo,hi=model.jnt_range[f['jid']]
                stop_stats[leg]['minimum_pin_angle_deg']=min(stop_stats[leg]['minimum_pin_angle_deg'],math.degrees(angle))
                stop_stats[leg]['maximum_pin_angle_deg']=max(stop_stats[leg]['maximum_pin_angle_deg'],math.degrees(angle))
                over=math.degrees(max(0.,lo-angle,angle-hi))
                stop_stats[leg]['max_overtravel_deg']=max(stop_stats[leg]['max_overtravel_deg'],over)
                stop_stats[leg]['near_stop_time_s']+=dt*(min(angle-lo,hi-angle)<math.radians(1.))
            for index in range(data.nefc):
                if data.efc_type[index]==mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT:
                    leg=pin_to_leg.get(int(data.efc_id[index]))
                    if leg is not None:
                        torque=abs(float(data.efc_force[index]))
                        stop_stats[leg]['peak_limit_torque_nm']=max(stop_stats[leg]['peak_limit_torque_nm'],torque)
                        stop_stats[leg]['limit_impulse_Nm_s']+=torque*dt
            if data.time+1e-10>=next_log:
                # Contacts/forces describe this integration step; positions at step1.
                forces={l:0. for l in LEGS}
                front_forces={l:0. for l in LEGS};rear_forces={l:0. for l in LEGS}
                wrench=np.zeros(6)
                for i,c in enumerate(data.contact):
                    gid=int(c.geom1) if int(c.geom1) in foot_geom and int(c.geom2)==ground else (int(c.geom2) if int(c.geom2) in foot_geom and int(c.geom1)==ground else None)
                    if gid is not None:
                        mujoco.mj_contactForce(model,data,i,wrench)
                        leg=foot_geom[gid];normal=max(0.,float(wrench[0]));forces[leg]+=normal
                        f=foot[leg];local=(c.pos-data.xpos[f['bid']])@data.xmat[f['bid']].reshape(3,3)
                        if local[0]>=.7*f['half_length']:front_forces[leg]+=normal
                        if local[0]<=-.7*f['half_length']:rear_forces[leg]+=normal
                tilts={l:math.degrees(math.acos(float(np.clip(data.xmat[f['bid']].reshape(3,3)[2,2],-1,1)))) for l,f in foot.items()}
                bodytilt=math.degrees(math.acos(float(np.clip(data.xmat[base,8],-1,1))))
                tracking=float(np.max(np.abs(data.ctrl[aids]-data.actuator_length[aids])))*180/math.pi
                raw=model.actuator_gainprm[aids,0]*data.ctrl[aids]+model.actuator_biasprm[aids,0]+model.actuator_biasprm[aids,1]*data.actuator_length[aids]+model.actuator_biasprm[aids,2]*data.actuator_velocity[aids]
                available=stall*np.maximum(0.,1.-np.maximum(abs(data.actuator_velocity[aids]),abs(reference.slope))/speed)
                util=float(np.max(np.abs(raw)/np.maximum(available,1e-8)))
                if data.time>=settle:
                    com=data.subtree_com[base].copy()
                    if start is None:start=com;start_yaw=math.atan2(data.xmat[base,3],data.xmat[base,0])
                    end=com;peak_tilt=max(peak_tilt,bodytilt);tracking_peak=max(tracking_peak,tracking);tracking_sum+=tracking;samples+=1;util_peak=max(util_peak,util)
                    fallen=fallen or data.xpos[base,2]<profile.get('fall_height_m',.065) or bodytilt>65
                    for level in loaded_times:
                        loaded_times[level]+=control_dt*sum(forces[l]>.1 and tilts[l]>float(level) for l in LEGS)
                    for leg,f in foot.items():
                        rotation=data.xmat[f['bid']].reshape(3,3)
                        pitch=math.degrees(math.atan2(-rotation[2,0],rotation[2,2]))
                        front=front_forces[leg]/forces[leg] if forces[leg]>0 else 0.
                        rear=rear_forces[leg]/forces[leg] if forces[leg]>0 else 0.
                        toe,edge=classify_edge_contact(forces[leg],pitch,front,rear)
                        st=toe_stats[leg];toe_dt=min(control_dt,max(0.,float(data.time)-settle))
                        st['toe'].update(toe,float(data.time),toe_dt);st['upright_toe'].update(toe and bodytilt<20.,float(data.time),toe_dt);st['either_edge'].update(edge,float(data.time),toe_dt)
                        if forces[leg]>=1.:
                            st['max_loaded_pitch_deg']=max(st['max_loaded_pitch_deg'],pitch)
                            st['min_loaded_pitch_deg']=min(st['min_loaded_pitch_deg'],pitch)
                            st['max_loaded_tilt_deg']=max(st['max_loaded_tilt_deg'],tilts[leg])
                            st['max_forward_force_fraction']=max(st['max_forward_force_fraction'],front)
                        front_height=float((f['front_bottom']@rotation.T+data.xpos[f['bid']])[:,2].min()-data.geom_xpos[ground,2])
                        rear_height=float((f['rear_bottom']@rotation.T+data.xpos[f['bid']])[:,2].min()-data.geom_xpos[ground,2])
                        toe_rows.append([float(data.time),leg,pitch,tilts[leg],bodytilt,forces[leg],front,rear,front_height,rear_height,float(data.qpos[f['qid']]),int(toe),int(edge)])
                        limits_pin=model.jnt_range[f['jid']];pin_angle=float(data.qpos[f['qid']])
                        margin=math.degrees(min(pin_angle-limits_pin[0],limits_pin[1]-pin_angle))
                        perleg[leg]['minimum_stop_margin_deg']=min(perleg[leg]['minimum_stop_margin_deg'],margin)
                        perleg[leg]['near_stop_time_s']+=control_dt*(margin<1.)
                        loaded=forces[leg]>.1;tip=loaded and tilts[leg]>30
                        if loaded:peak_loaded=max(peak_loaded,tilts[leg]);perleg[leg]['loaded_tilt_peak_deg']=max(perleg[leg]['loaded_tilt_peak_deg'],tilts[leg])
                        episodes[leg]=episodes[leg]+control_dt if tip else 0.;longest=max(longest,episodes[leg]);perleg[leg]['loaded_tip_s']+=control_dt*tip
                        perleg[leg]['max_passive_actuator_torque_Nm']=max(perleg[leg]['max_passive_actuator_torque_Nm'],abs(float(data.qfrc_actuator[f['vid']])))
                rows.append([float(data.time),*data.subtree_com[base],bodytilt,tracking,util,*[v for l in LEGS for v in (tilts[l],forces[l],float(data.qpos[foot[l]['qid']]))]])
                next_log+=control_dt
            if renderer and data.time>=next_video:
                camera.lookat[:]=data.xpos[base];renderer.update_scene(data,camera=camera);frame=renderer.render();writer.append_data(frame);next_video+=.05
                for fraction in (1/3,2/3):
                    if data.time>=duration*fraction and fraction not in snapshots:
                        from PIL import Image
                        Image.fromarray(frame).save(path/f'frame_{len(snapshots)+1}.png');snapshots.add(fraction)
    finally:
        if writer:writer.close()
        if renderer:renderer.close()
    toe_result={}
    for leg,st in toe_stats.items():
        toe_result[leg]={k:(v.result() if isinstance(v,EpisodeCounter) else v) for k,v in st.items()}
        if st['max_loaded_pitch_deg']==-180.:
            toe_result[leg]['max_loaded_pitch_deg']=None;toe_result[leg]['min_loaded_pitch_deg']=None
    displacement=end-start
    result=dict(hard_stop=dict(settings=stop_settings,feet=stop_stats,max_overtravel_deg=max(f['max_overtravel_deg'] for f in stop_stats.values()),peak_limit_torque_nm=max(f['peak_limit_torque_nm'] for f in stop_stats.values()),note='Numerical near-rigid constraint, not literal zero penetration or printed bumper strength. Reaction measured only from joint-limit constraint rows; all physics steps included.'),foot_variant=variant_info,gait_id=gait['id'],pad_mode=pad_mode,duration_s=duration,settle_s=settle,scale=scale,
        mu_high=mu_high,mu_low=mu_low,trim_m=trim_m,damping=damping,initial_pitch_deg=initial_pitch_deg,reference_mode=reference_mode,joint_limit_mode=joint_limit_mode,
        artificial_push=dict(force_x_N=push_N,start_s=push_start_s,duration_s=push_duration_s),
        speed_m_s=float(displacement[0]/(duration-settle)),drift_m=float(displacement[1]),distance_m=float(displacement[0]),
        fallen=bool(fallen),body_tilt_peak_deg=peak_tilt,loaded_tilt_peak_deg=peak_loaded,
        loaded_tilt_time_s=loaded_times,longest_loaded_tip_s=longest,tracking_peak_deg=tracking_peak,
        tracking_mean_peak_deg=tracking_sum/max(1,samples),torque_utilization_peak=util_peak,feet=perleg,
        wall_time_s=time.monotonic()-wall,model_mass_kg=float(model.body_mass.sum()),
        complete_cycles=(duration-settle)*gait['frequency_hz']*scale,
        caveat='Floor-induced tipping model only, NOT reproduction of bracket/rubber mechanical latch. Convex foot hull, unmeasured pad friction/damping, no pad lip geometry, estimated 6V torque-speed envelope. No measured motor controller or heat model. Electrical joint-limit hypothesis, if selected, does NOT establish mechanical clearance.',
        friction_model='Per-contact sole/edge classification in foot-local coordinates with constraints rebuilt after friction changes; trimmed removes both fore/aft sole ends.',
        control_model='20ms outward-v2 foot-space target slew and unmeasured timed-servo reference hypothesis; passive feet initialized level once, never actuated. Utilization uses unclipped PD demand, not saturated delivered torque.')
    result['initial_state']=initial_state
    result['gait_sha256']=hashlib.sha256(json.dumps(gait,sort_keys=True,separators=(',',':')).encode()).hexdigest()
    result['toe_contact']=dict(loaded_threshold_N=1.,legacy_loaded_threshold_N=.1,pitch_threshold_deg=10.,edge_region_fraction=.7,edge_force_fraction=.8,sustained_duration_s=.1,sample_interval_s=.02,definition='Toe: >=1N ground load, signed sole pitch>10deg, >=80% normal force at local +X outer30% of foot. Either-edge also counts signedpitch<-10deg with rear-edge force. Event credited after100ms continuous. Foot-local +X is nominal robot-forward for all legs. No latch inference.',feet=toe_result)
    if path:
        with (path/'toe_trace.csv').open('w',newline='') as f:
            writer=csv.writer(f);writer.writerow(['time_s','leg','signed_sole_pitch_deg','world_sole_tilt_deg','body_tilt_deg','normal_N','front_force_fraction','rear_force_fraction','front_sole_height_m','rear_sole_height_m','pin_rad','toe_edge','either_edge']);writer.writerows(toe_rows)
        (path/'metrics.json').write_text(json.dumps(result,indent=2)+'\n')
        with (path/'trace.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['time_s','com_x','com_y','com_z','body_tilt_deg','tracking_peak_deg','torque_utilization']+[l+'_'+n for l in LEGS for n in ('tilt_deg','normal_N','pin_rad')]);w.writerows(rows)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--gait',default='gaits/forward120/passive-foot-crawl.json');p.add_argument('--mode',choices=['full','sole','trimmed'],default='full');p.add_argument('--duration',type=float,default=12);p.add_argument('--out',default='artifacts/foot_catch_research/smoke');p.add_argument('--video',action='store_true');a=p.parse_args()
    print(json.dumps(run_trial(json.loads(Path(a.gait).read_text()),pad_mode=a.mode,duration=a.duration,record_dir=a.out,video=a.video),indent=2))

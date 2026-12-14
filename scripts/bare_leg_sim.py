"""Matched hinged-foot versus CAD shank-end contact; no robot access.

Both variants enable the same convex CAD shank collision omitted by the prior
model. Bare removes the entire pad subtree; it does not invent a sphere or pad.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'.sim-deps'))
import mujoco
import numpy as np
from scripts.paired_stop_sim import to_cad, wrap, configure_stiff_stops, rebuild_contact_constraints
from me193.shared import validate_gait,sample_gait
from me193.leg_coordinates import MODEL_ID,planar_fk
from me193.robot.trajectory_transition import slew_foot_targets
from me193.sim.timed_reference import TimedReference

LEGS=('fl','fr','rl','rr')
SHANK_MESH={'fl':'part_040','rl':'part_050','rr':'part_060','fr':'part_070'}


def build_model(foot_mode='bare',timestep=.001,tip_dir=None):
    if tip_dir is not None and foot_mode!='bare':raise ValueError('Fixed tips require bare shanks')
    if foot_mode not in ('bare','hinged'):raise ValueError('Expected bare or hinged')
    path=ROOT/'models/cad_mass_v5/robot.xml'
    tree=ET.fromstring(path.read_text());compiler=tree.find('compiler')
    meshdir=compiler.get('meshdir','')
    for mesh in tree.findall('asset/mesh'):
        mesh.set('file',str((path.parent/meshdir/mesh.get('file')).resolve()))
        if tip_dir is not None and mesh.get('name') in SHANK_MESH.values():
            mesh.set('file',str((Path(tip_dir)/Path(mesh.get('file')).name).resolve()))
    compiler.attrib.pop('meshdir',None)
    settings=configure_stiff_stops(tree,timestep,max(.001,2*timestep))
    removed_mass=0.
    for leg in LEGS:
        lower=tree.find(f".//body[@name='{leg}_lower']")
        if tip_dir is not None:
            # Same estimated 9 g addition and parallel-axis correction as the fixed-tip trials.
            inert=lower.find('inertial')
            mass=float(inert.get('mass'));extra=.009
            pos=np.fromstring(inert.get('pos'),sep=' ')
            tip=np.fromstring(lower.find('site').get('pos'),sep=' ')*.92
            d=tip-pos
            delta=mass*extra/(mass+extra)*(d@d*np.eye(3)-np.outer(d,d))
            inertia=np.fromstring(inert.get('fullinertia'),sep=' ')+delta[[0,1,2,0,0,1],[0,1,2,1,2,2]]
            inert.set('mass',str(mass+extra));inert.set('pos',' '.join(map(str,pos+d*extra/(mass+extra))))
            inert.set('fullinertia',' '.join(map(str,inertia)))
        # All other shank geoms are visual-only; retain exactly that CAD mesh.
        ET.SubElement(lower,'geom',name=leg+'_shank_contact',type='mesh',mesh=SHANK_MESH[leg],
                      group='3',rgba='.3 .5 .9 .25',friction='.6 .005 .0001',priority='1')
        if foot_mode=='bare':
            pad=lower.find(f"body[@name='{leg}_pad']")
            removed_mass+=sum(float(x.get('mass')) for x in pad.iter('inertial'))
            lower.remove(pad)
    model=mujoco.MjModel.from_xml_string(ET.tostring(tree,encoding='unicode'))
    info=dict(foot_mode=foot_mode,removed_foot_mass_kg=removed_mass,
              model_mass_kg=float(model.body_mass.sum()),stop_settings=settings,
              collision_change='Identical CAD shank convex collision enabled in both variants; bare pad subtrees removed completely.',
              collision_caveat='Convex hull closes fork/pin holes and may bridge concavities. No rounded cap, rubber pad or mechanical latch added.')
    if tip_dir is not None:
        info.update(collision_change='Fixed-tip meshes with 9 g added per leg',
                    collision_caveat='Convex tip hulls and assumed friction. No contact compliance fit.')
    return model,json.loads(path.with_name('profile.json').read_text()),info


def geom_vertices(model,gid):
    kind=model.geom_type[gid]
    if kind==mujoco.mjtGeom.mjGEOM_MESH:
        mesh=model.geom_dataid[gid];start=model.mesh_vertadr[mesh];count=model.mesh_vertnum[mesh]
        return model.mesh_vert[start:start+count].astype(float)
    if kind==mujoco.mjtGeom.mjGEOM_BOX:
        return np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)])*model.geom_size[gid]
    raise ValueError('Unsupported robot collision geometry '+str(kind))


def collision_floor(model,data):
    """Minimum of ALL actual robot collision meshes/boxes, excluding ground."""
    return min(float((geom_vertices(model,g)@data.geom_xmat[g].reshape(3,3).T+data.geom_xpos[g])[:,2].min())
               for g in range(model.ngeom) if model.geom_bodyid[g]!=0 and (model.geom_contype[g] or model.geom_conaffinity[g]))


def run_trial(gait,foot_mode='bare',duration=30.,scale=.25,mu=None,timestep=.001,
              record_dir=None,video=False,settle=3.,tip_dir=None,controller=None,rear_mu=None):
    wall=time.monotonic();gait=validate_gait(gait)
    if gait['model_id']!=MODEL_ID:raise ValueError('Requires outward-v2 gait')
    if not duration>settle>=0 or not 0<scale<=1:raise ValueError('Invalid timing')
    mu=(.6 if foot_mode=='bare' else 1.8) if mu is None else mu
    if not math.isfinite(mu) or mu<0:raise ValueError('Invalid friction')
    if rear_mu is None:rear_mu=mu
    if not math.isfinite(rear_mu) or rear_mu<0:raise ValueError('Invalid rear friction')
    model,profile,model_info=build_model(foot_mode,timestep,tip_dir);data=mujoco.MjData(model)
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    names=list(gait['joints']);jids=np.array([model.joint(n).id for n in names])
    qids=model.jnt_qposadr[jids];vids=model.jnt_dofadr[jids]
    aids=np.array([model.actuator(n).id for n in names]);base=model.body('base').id;ground=model.geom('ground').id
    root_q=int(model.jnt_qposadr[model.joint('root').id]);target=sample_gait(gait,0);cad=to_cad(profile,target)
    for frame in gait['trajectory']['frames']:
        mapped=to_cad(profile,frame['positions'])
        for n,jid in zip(names,jids):
            if model.jnt_limited[jid] and not model.jnt_range[jid,0]-1e-8<=mapped[n]<=model.jnt_range[jid,1]+1e-8:
                raise ValueError('CAD joint limit violated: '+n)
    for n,qid,aid in zip(names,qids,aids):data.qpos[qid]=cad[n];data.ctrl[aid]=cad[n]
    pins={}
    if foot_mode=='hinged':
        for leg in LEGS:
            jid=model.joint(leg+'_foot_pin').id;qid=model.jnt_qposadr[jid]
            angle=wrap(-cad[leg+'_hip']-cad[leg+'_knee'])
            if not model.jnt_range[jid,0]<=angle<=model.jnt_range[jid,1]:raise ValueError('Initial sole-down outside original stop '+leg)
            data.qpos[qid]=angle;pins[leg]=(jid,qid)
    shank_geoms={model.geom(leg+'_shank_contact').id:leg for leg in LEGS}
    toe_sites={leg:model.site(leg+'_toe').id for leg in LEGS}
    contact_geoms=dict(shank_geoms)
    if foot_mode=='hinged':contact_geoms.update({model.geom(leg+'_foot').id:leg for leg in LEGS})
    # Override only intended end-contact surfaces; other collision friction unchanged.
    for gid,leg in contact_geoms.items():
        model.geom_friction[gid,0]=rear_mu if leg.startswith('r') else mu
    mujoco.mj_forward(model,data);floor_before=collision_floor(model,data)
    data.qpos[root_q+2]+=.002-floor_before;mujoco.mj_forward(model,data)
    initial=dict(qpos=data.qpos.tolist(),qvel=data.qvel.tolist(),ctrl=data.ctrl.tolist(),collision_floor_m=collision_floor(model,data))
    initial['sha256']=hashlib.sha256(json.dumps(initial,sort_keys=True).encode()).hexdigest()
    reference=TimedReference([cad[n] for n in names],mode='previous_reference')
    torque_sq=np.zeros(len(aids))
    torque_peak=np.zeros(len(aids))
    sample_count=0
    stall=profile['actuator']['torque_limit_nm'];speed=profile['actuator']['speed_limit_rad_s']
    rate=gait.get('metadata',{}).get('target_slew_rad_s',5.)*scale;control_dt=.02;dt=float(model.opt.timestep)
    max_depth={leg:max(planar_fk(f['positions'][leg+'_hip'],f['positions'][leg+'_knee'])[1] for f in gait['trajectory']['frames']) for leg in LEGS}
    next_control=next_log=next_video=0.;rows=[];start=end=None;start_time=end_time=None
    roll_min=float('inf');roll_max=-float('inf');rl_min=rl_max=None;peak_tilt=tracking_peak=util_peak=0.;fallen=False
    max_over=0.;unintended=loss_time=slip_distance=0.;rl_samples=0;rl_support_loss=0.;self_contact_time=0.;self_contact_peak=0.
    contact_time={l:0. for l in LEGS};slip_by_leg={l:0. for l in LEGS};normal_peak={l:0. for l in LEGS}
    path=Path(record_dir) if record_dir else None
    if path:path.mkdir(parents=True,exist_ok=True)
    renderer=writer=None;snapshots=set()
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
                if controller is None or t < settle:
                    desired=sample_gait(gait,max(0.,t-settle)*scale)
                    target=slew_foot_targets(config,target,desired,control_dt,rate)
                else:
                    # Inverse of the signed joint increments in to_cad().
                    actual={n:target[n]+wrap(data.qpos[q]-cad[n])*(-1 if n.startswith('r') else 1)
                            for n,q in zip(names,qids)}
                    target=controller(t-settle,actual)
                cad=to_cad(profile,target)
                reference.command([cad[n] for n in names],t,control_dt,data.qpos[qids]);next_control+=control_dt
            data.ctrl[aids]=reference.value(t)
            limits=stall*np.maximum(0.,1.-np.abs(data.qvel[vids])/speed)
            model.actuator_forcerange[aids,0]=-limits;model.actuator_forcerange[aids,1]=limits
            mujoco.mj_step1(model,data)
            # Contact friction must be applied before rebuilding constraint rows.
            changed=False
            for c in data.contact:
                pair=(int(c.geom1),int(c.geom2))
                if ground in pair:
                    for gid in pair:
                        if gid in contact_geoms:
                            c.friction[:2]=model.geom_friction[gid,0]
                            changed=True
            if changed:rebuild_contact_constraints(model,data)
            mujoco.mj_step2(model,data)
            for jid,qid in pins.values():
                lo,hi=model.jnt_range[jid];q=data.qpos[qid]
                max_over=max(max_over,math.degrees(max(0.,lo-q,q-hi)))
            if not np.isfinite(data.qpos).all():raise ValueError('Nonfinite simulation state')
            # Peak guards cover every physics step, not only the 20ms trace.
            roll=math.degrees(math.atan2(data.xmat[base,7],data.xmat[base,8]))
            bodytilt=math.degrees(math.acos(float(np.clip(data.xmat[base,8],-1,1))))
            tracking=float(np.max(np.abs(data.ctrl[aids]-data.actuator_length[aids])))*180/math.pi
            raw=model.actuator_gainprm[aids,0]*data.ctrl[aids]+model.actuator_biasprm[aids,0]+model.actuator_biasprm[aids,1]*data.actuator_length[aids]+model.actuator_biasprm[aids,2]*data.actuator_velocity[aids]
            available=stall*np.maximum(0.,1.-np.maximum(abs(data.actuator_velocity[aids]),abs(reference.slope))/speed)
            util=float(np.max(np.abs(raw)/np.maximum(available,1e-8)))
            swing=max_depth['rl']-planar_fk(target['rl_hip'],target['rl_knee'])[1]>.003
            if data.time>=settle:
                torque=data.actuator_force[aids]
                torque_sq+=torque*torque
                np.maximum(torque_peak,np.abs(torque),out=torque_peak)
                sample_count+=1
                roll_min=min(roll_min,roll);roll_max=max(roll_max,roll)
                peak_tilt=max(peak_tilt,bodytilt);tracking_peak=max(tracking_peak,tracking);util_peak=max(util_peak,util)
                fallen=fallen or data.xpos[base,2]<profile.get('fall_height_m',.065) or bodytilt>65
                if swing:
                    rl_min=roll if rl_min is None else min(rl_min,roll);rl_max=roll if rl_max is None else max(rl_max,roll)
            if data.time+1e-10>=next_log:
                forces={l:0. for l in LEGS};slip={l:0. for l in LEGS};unexpected_force=0.;self_force=0.;wrench=np.zeros(6)
                for i,c in enumerate(data.contact):
                    pair=(int(c.geom1),int(c.geom2))
                    if ground not in pair:
                        mujoco.mj_contactForce(model,data,i,wrench)
                        self_force+=max(0.,float(wrench[0]));continue
                    gid=pair[0] if pair[1]==ground else pair[1]
                    mujoco.mj_contactForce(model,data,i,wrench);normal=max(0.,float(wrench[0]))
                    if gid not in contact_geoms:unexpected_force+=normal;continue
                    leg=contact_geoms[gid]
                    if gid in shank_geoms and np.linalg.norm(c.pos-data.site_xpos[toe_sites[leg]])>.04:
                        unexpected_force+=normal;continue
                    forces[leg]+=normal
                    if normal>=1.:
                        jacp=np.zeros((3,model.nv));jacr=np.zeros((3,model.nv))
                        mujoco.mj_jac(model,data,jacp,jacr,c.pos,int(model.geom_bodyid[gid]))
                        slip[leg]=max(slip[leg],float(np.linalg.norm((jacp@data.qvel)[:2])))
                if data.time>=settle:
                    com=data.subtree_com[base].copy()
                    sample_dt=0. if start is None else float(data.time)-end_time
                    if start is None:
                        start=com;start_time=float(data.time)
                        heading=math.atan2(data.xmat[base,3],data.xmat[base,0])
                    end=com;end_time=float(data.time)
                    unintended+=sample_dt*(unexpected_force>=1.)
                    self_contact_time+=sample_dt*(self_force>=1.);self_contact_peak=max(self_contact_peak,self_force)
                    loss_time+=sample_dt*(sum(v>=1. for v in forces.values())<3)
                    for leg in LEGS:
                        contact_time[leg]+=sample_dt*(forces[leg]>=1.);normal_peak[leg]=max(normal_peak[leg],forces[leg])
                        slip_by_leg[leg]+=sample_dt*slip[leg]
                    if swing:
                        rl_samples+=1
                        rl_support_loss+=sample_dt*any(forces[l]<1. for l in LEGS if l!='rl')
                rows.append([float(data.time),*data.subtree_com[base],bodytilt,roll,tracking,util,int(swing),unexpected_force,
                             *[v for l in LEGS for v in (forces[l],slip[l])]])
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
    if start is None or end_time<=start_time:raise ValueError('Insufficient measured duration')
    elapsed=end_time-start_time;displacement=end-start
    result=dict(foot_mode=foot_mode,model=model_info,model_mass_kg=model_info['model_mass_kg'],
        duration_s=float(data.time),settle_s=settle,measured_duration_s=elapsed,scale=scale,mu=mu,rear_mu=rear_mu,timestep_s=dt,
        speed_m_s=float(displacement[0]/elapsed),signed_drift_m=float(displacement[1]),drift_m=abs(float(displacement[1])),
        distance_m=float(displacement[0]),complete_cycles=elapsed*gait['frequency_hz']*scale,
        heading_change_deg=math.degrees(wrap(math.atan2(data.xmat[base,3],data.xmat[base,0])-heading)),
        body_tilt_peak_deg=peak_tilt,roll_min_deg=roll_min,roll_max_deg=roll_max,
        rl_swing_roll_min_deg=rl_min,rl_swing_roll_max_deg=rl_max,rl_swing_samples=rl_samples,
        torque_rms_nm=dict(zip(names,np.sqrt(torque_sq/sample_count).tolist())),
        torque_peak_nm=dict(zip(names,torque_peak.tolist())),
        tracking_peak_deg=tracking_peak,torque_utilization_peak=util_peak,fallen=bool(fallen),
        hard_stop=dict(present=bool(pins),max_overtravel_deg=max_over),unintended_ground_contact_time_s=unintended,
        self_collision_time_s=self_contact_time,self_collision_peak_N=self_contact_peak,
        support_loss_time_s=loss_time,rl_swing_support_loss_time_s=rl_support_loss,
        slip_distance_m=sum(slip_by_leg.values()),slip_by_leg_m=slip_by_leg,contact_time_s=contact_time,normal_peak_N=normal_peak,
        initial_state=initial,gait_sha256=hashlib.sha256(json.dumps(gait,sort_keys=True).encode()).hexdigest(),wall_time_s=time.monotonic()-wall,
        caveat='Estimated mass and 6V torque-speed envelope; unmeasured friction. Arm zero posture only, not measured physical arm. No rounding/cap added. Bare shank convex hull may bridge fork concavity. No physical validation.',
        roll_convention='Negative signed roll means robot left (+Y) side down.',
        slip_definition='Sum across legs of maximum loaded material-point tangential speed integrated at 20ms, >=1N load; numerical contact approximation, not measured frictional work.',
        support_loss_definition='Fewer than three intended end contacts carrying >=1N; RL subset checks other three during planned >=3mm RL lift.',
        peak_sampling='Tracking, torque utilization, body tilt/roll, RL swing roll, fall and stop overtravel evaluated every physics step. Contact time/slip metrics sampled at20ms.',
        intended_contact_definition='Hinged pad or retained shank contact within 40mm of distal pin. Ground contact on other robot geoms or proximal shank counts as unintended.')
    if tip_dir is not None:
        result['caveat']='Estimated fixed-tip inertia, torque-speed envelope and friction. No physical validation.'
        result['intended_contact_definition']='Rigid shank mesh contact within 40 mm of the distal reference site. No pad or pin joint.'
    if controller is not None:
        result['complete_cycles']=controller.runtime.phase_time*gait['frequency_hz']
    if path:
        (path/'metrics.json').write_text(json.dumps(result,indent=2)+'\n')
        with (path/'trace.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['time_s','com_x','com_y','com_z','body_tilt_deg','signed_roll_deg','tracking_peak_deg','torque_utilization','rl_swing','unexpected_ground_N']+[l+'_'+n for l in LEGS for n in ('normal_N','slip_m_s')]);w.writerows(rows)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--gait',default='gaits/forward120/supported-crawl.json');p.add_argument('--mode',default='bare',choices=['bare','hinged']);p.add_argument('--duration',type=float,default=12);p.add_argument('--out',default='artifacts/bare_leg_research/smoke');p.add_argument('--video',action='store_true');a=p.parse_args()
    print(json.dumps(run_trial(json.loads(Path(a.gait).read_text()),foot_mode=a.mode,duration=a.duration,record_dir=a.out,video=a.video),indent=2))

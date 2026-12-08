"""Isolated timed-command sensitivity runner; original runner remains unchanged."""
from .timed_reference import TimedReference, TimedReserveObserver
from pathlib import Path
import csv
import hashlib
import json
import math
import os
import xml.etree.ElementTree as ET
import numpy as np
from me193.shared import validate_gait
from .gaits import sample, ik_targets
from .model import JOINTS

def run_trial(gait, model_path='models/robot.xml', duration=8., settle=1., record_dir=None,
              environment='flat', disabled_motor=None, use_ik=False, video=False,
              pad_friction=None,paddle_slew_rad_s=1.0,initial_sole_clearance_m=None,
              observer=None,control_interval_s=.02,force_pulses=None,reference_mode="previous_reference"):
    if control_interval_s is None: raise ValueError("Timed commands require an explicit control interval")
    if observer is not None and not isinstance(observer,TimedReserveObserver): raise ValueError("Use TimedReserveObserver for aligned timed-command qualification")
    import mujoco
    gait=validate_gait(gait)
    if set(gait['joints'])!=set(JOINTS):raise ValueError('Gait must contain exactly the configured simulator joints')
    if duration<=settle or settle<0:raise ValueError('duration must exceed nonnegative settle time')
    if environment not in ('flat','obstacles','wind'):raise ValueError('Unknown environment')
    if disabled_motor is not None and disabled_motor not in JOINTS:raise ValueError('Unknown motor')
    if control_interval_s is not None and (isinstance(control_interval_s,bool) or not isinstance(control_interval_s,(float,int)) or not math.isfinite(control_interval_s) or not .001<=control_interval_s<=.1):
        raise ValueError('Control interval must be finite in .001..0.1 seconds')
    if force_pulses is not None and not isinstance(force_pulses,(list,tuple)):raise ValueError('Force pulses must be a list')
    pulses=[]
    for pulse in force_pulses or []:
        if not isinstance(pulse,dict) or set(pulse)-{'start_s','duration_s','force_N','torque_Nm'}:raise ValueError('Invalid force pulse fields')
        start_time=pulse.get('start_s');length=pulse.get('duration_s')
        if any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in (start_time,length)) or start_time<0 or length<=0:raise ValueError('Invalid pulse timing')
        vectors=[]
        for key in ('force_N','torque_Nm'):
            vector=pulse.get(key,[0,0,0])
            if not isinstance(vector,(list,tuple)) or len(vector)!=3 or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in vector):
                raise ValueError('Pulse force and torque need three finite components each')
            vectors.extend(vector)
        wrench=np.asarray(vectors,dtype=float)
        pulses.append((start_time,length,wrench))
    model_path=Path(model_path).resolve()
    xml=model_path.read_text()
    profile_path=model_path.parent/'profile.json'
    profile=json.loads(profile_path.read_text()) if profile_path.exists() else {}
    motor_spec=profile.get('actuator',{})
    expected_stall=motor_spec.get('torque_limit_nm')
    expected_speed=motor_spec.get('speed_limit_rad_s')
    if expected_stall is None or expected_speed is None:
        raise ValueError('Timed reserve study requires an explicitly specified motor curve')
    if observer is None:
        observer=TimedReserveObserver(settle_s=settle,control_interval_s=control_interval_s,stall_nm=expected_stall,no_load_rad_s=expected_speed)
    expected=(settle,control_interval_s,expected_stall,expected_speed)
    observed=(observer.settle,observer.control_dt,observer.stall,observer.no_load)
    if not all(math.isclose(a,b,rel_tol=0,abs_tol=1e-10) for a,b in zip(expected,observed)):
        raise ValueError('Timed observer window, control period and motor curve must match the trial')
    if ET.fromstring(xml).get('model')!=gait['model_id']:raise ValueError('Gait model_id does not match the simulator model')
    if environment=='obstacles':
        xml=xml.replace('</worldbody>','<geom name="obstacle" type="box" pos=".5 0 .025" size=".025 .4 .025" rgba=".9 .3 .2 1"/></worldbody>')
    # XML strings have no source directory: explicitly resolve external assets.
    root=ET.fromstring(xml);compiler=root.find('compiler')
    asset_hashes={}
    for kind in ('mesh','texture','hfield'):
        directory=compiler.get(kind+'dir','') if compiler is not None else ''
        for asset in root.findall('asset/'+kind):
            if asset.get('file'):
                file=(model_path.parent/directory/asset.get('file')).resolve()
                try:asset_key=str(file.relative_to(model_path.parent))
                except ValueError:asset_key=os.path.relpath(file,model_path.parent)
                asset_hashes[asset_key]=hashlib.sha256(file.read_bytes()).hexdigest()
                asset.set('file',str(file))
    if compiler is not None:
        for attr in ('meshdir','texturedir','assetdir'):
            compiler.attrib.pop(attr,None)
    if video:
        # Visual-only world rulers: explicit 10 cm spacing, no collision or mass.
        world=root.find('worldbody')
        for index in range(-10,31):
            for side in (-1,1):
                ET.SubElement(world,'geom',dict(name=f'video_ruler_{index}_{side}',type='box',
                    pos=f'{index*.1} {side*.35} .001',size='.0015 .015 .001',
                    rgba='.8 .8 .8 1',contype='0',conaffinity='0',mass='0',group='2'))
    model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));data=mujoco.MjData(model)
    ik_sampler=ik_targets
    if use_ik and gait['model_id']!='me193-provisional-v1':
        if not profile.get('legs'):raise ValueError('CAD IK requires actual leg geometry in profile.json')
        from me193.cad.kinematics import fk,ik
        def ik_sampler(t):
            positions=dict(profile['home_pose'])
            for leg,phase in (('fl',0.),('fr',math.pi)):
                theta=2*math.pi*.5*t+phase
                target=fk(profile,leg)
                target[0]+=.01*math.cos(theta)
                target[2]+=.008*max(0.,math.sin(theta))
                h,k=ik(profile,leg,target)
                positions[leg+'_hip']=h;positions[leg+'_knee']=k
            return positions
    if pad_friction:
        for name,coefficients in pad_friction.items():
            geom=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,name)
            values=np.asarray(coefficients,dtype=float)
            if geom<0 or values.shape!=(3,) or not np.all(np.isfinite(values)) or np.any(values<0):
                raise ValueError('Pad friction requires a real geom and three nonnegative finite coefficients')
            model.geom_friction[geom]=values
            # Equal-priority contacts use the maximum coefficient: let the pad
            # override the floor, otherwise a slippery rear pad stays grippy.
            model.geom_priority[geom]=int(np.max(model.geom_priority))+1
    ids=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n) for n in JOINTS]
    if min(ids)<0:raise ValueError('Model joint mapping differs from gait joint names')
    qids=[int(model.jnt_qposadr[i]) for i in ids];vids=[int(model.jnt_dofadr[i]) for i in ids]
    aids=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_ACTUATOR,n) for n in JOINTS]
    if min(aids)<0:raise ValueError('Model must supply named position actuators')
    for name,jid,aid in zip(JOINTS,ids,aids):
        definition=gait['joints'][name]
        low=definition['offset_rad']-abs(definition['amplitude_rad'])
        high=definition['offset_rad']+abs(definition['amplitude_rad'])
        if model.jnt_limited[jid] and (low<model.jnt_range[jid,0]-1e-8 or high>model.jnt_range[jid,1]+1e-8):
            raise ValueError(f'Gait exceeds joint limits: {name}')
    base=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'base')
    target=ik_sampler(0) if use_ik else sample(gait,0)
    for name,qid,aid in zip(JOINTS,qids,aids):data.qpos[qid]=target[name];data.ctrl[aid]=target[name]
    passive_feet={}
    for leg,item in profile.get('legs',{}).items():
        name=leg+'_foot_pin'
        if name not in profile.get('passive_joints',{}):continue
        jid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,name)
        bid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,leg+'_pad')
        if min(jid,bid)<0:raise ValueError('Passive foot profile differs from model')
        normal=np.asarray(item.get('sole_normal_local',[0.,0.,-1.]),dtype=float)
        if normal.shape!=(3,) or not np.isfinite(normal).all() or not np.isclose(np.linalg.norm(normal),1.):raise ValueError('Foot sole normal must be a finite unit vector')
        qid=int(model.jnt_qposadr[jid]);vid=int(model.jnt_dofadr[jid])
        if profile.get('passive_foot_initialization')=='sole_down':
            # CAD links share +Y hinge axes and reproduce sole-down at all q=0.
            # This sets only the initial free configuration, never control torque.
            angle=-target[item['hip_joint']]-target[item['knee_joint']]
            if model.jnt_limited[jid] and not model.jnt_range[jid,0]<=angle<=model.jnt_range[jid,1]:
                raise ValueError(f'Initial sole-down foot pose exceeds CAD interference range: {name}')
            data.qpos[qid]=angle
        passive_feet[leg]=dict(jid=jid,bid=bid,qid=qid,vid=vid,normal=normal)
    mujoco.mj_forward(model,data)
    period=1./((.5 if gait['model_id']!='me193-provisional-v1' else 1.) if use_ik else gait['frequency_hz'])
    lift_tracker=None;lift_rows=[];base_initial_translation=np.zeros(3);initial_clearance_before=None
    if passive_feet:
        from .clearance import FootLiftTracker
        lift_tracker=FootLiftTracker(model,data,profile,period,settle)
    if initial_sole_clearance_m is not None:
        if isinstance(initial_sole_clearance_m,bool) or not isinstance(initial_sole_clearance_m,(int,float)) or not math.isfinite(initial_sole_clearance_m) or not 0<=initial_sole_clearance_m<=.1:
            raise ValueError('Initial sole clearance must be a finite distance in0..0.1m')
        if lift_tracker is None:raise ValueError('Initial sole clearance needs actual foot meshes')
        free_joint=int(model.body_jntadr[base])
        if free_joint<0 or model.jnt_type[free_joint]!=mujoco.mjtJoint.mjJNT_FREE or model.body_parentid[base]!=0:
            raise ValueError('Initial sole clearance requires a free base attached to world')
        initial_clearance_before=min(lift_tracker.clearances().values())
        normal=data.geom_xmat[lift_tracker.ground].reshape(3,3)[:,2]
        base_initial_translation=normal*(initial_sole_clearance_m-initial_clearance_before)
        address=int(model.jnt_qposadr[free_joint]);data.qpos[address:address+3]+=base_initial_translation
        mujoco.mj_forward(model,data)
    foot_stats={}
    for leg,p in passive_feet.items():
        initial_normal=data.xmat[p['bid']].reshape(3,3)@p['normal']
        initial_tilt=math.degrees(math.acos(float(np.clip(-initial_normal[2],-1.,1.))))
        foot_stats[leg]=dict(initial_sole_tilt_deg=initial_tilt,initial_inverted=bool(initial_normal[2]>=0.),
            maximum_sole_tilt_deg=initial_tilt,maximum_motion_sole_tilt_deg=initial_tilt if settle==0 else 0.,inverted_steps=0,
            inverted_motion_steps=0,minimum_pin_angle_rad=float(data.qpos[p['qid']]),maximum_pin_angle_rad=float(data.qpos[p['qid']]),
            maximum_actuator_torque_Nm=0.)
    foot_rows=[]
    foot_geom_to_leg={gi:leg for leg,p in passive_feet.items() for gi in range(model.ngeom) if model.geom_bodyid[gi]==p['bid']}
    foot_contact={leg:dict(motion_steps=0,loaded_motion_steps=0,unloaded_motion_steps=0,
        peak_normal_force_N=0.,loaded_threshold_N=.1) for leg in passive_feet}
    foot_contact_rows=[]
    previous_targets=dict(target)
    timed_reference=TimedReference(data.ctrl.copy(),reference_mode)
    if not math.isfinite(paddle_slew_rad_s) or not .05<=paddle_slew_rad_s<=5:
        raise ValueError('Paddle slew must be in .05..5 rad/s, matching robot configuration')
    renderer=None;writer=None;frames=[];rows=[];start=None;end=None;energy=0.;impact=0.;contact_peak=0.;fallen=False
    initial_height=float(data.xpos[base,2])
    base_start=None;base_end=None;cycle_end=None;completed_cycles=0;heading_start=None;max_tilt=0.
    previous_heading=None;unwrapped_heading=0.;max_heading_error=0.
    limit_margins={name:float('inf') for name,jid in zip(JOINTS,ids) if model.jnt_limited[jid]}
    path=Path(record_dir) if record_dir else None
    if path:path.mkdir(parents=True,exist_ok=True)
    if video and path:
        import imageio.v2 as imageio
        from PIL import Image,ImageDraw
        renderer=mujoco.Renderer(model,height=640,width=960)
        writer=imageio.get_writer(str(path/'gait.mp4'),fps=30,codec='libx264',quality=8)
        camera=mujoco.MjvCamera();camera.azimuth=135;camera.elevation=-23;camera.distance=1.0
    next_frame=0.;next_log=0.;next_control=0.
    control_dt=model.opt.timestep if control_interval_s is None else control_interval_s
    if control_dt+1e-12<model.opt.timestep:raise ValueError('Control interval cannot be smaller than physics timestep')
    if not math.isclose(control_dt/model.opt.timestep,round(control_dt/model.opt.timestep),abs_tol=1e-9):raise ValueError('Control interval must be a whole number of physics steps')
    actuator_spec=profile.get('actuator',{})
    stall=actuator_spec.get('torque_limit_nm')
    no_load=actuator_spec.get('speed_limit_rad_s')
    joint_min=data.qpos[qids].copy();joint_max=joint_min.copy()
    try:
        for _ in range(int(math.ceil(duration/model.opt.timestep))):
            t=float(data.time)
            if control_interval_s is None or t+1e-10>=next_control:
                targets=ik_sampler(max(0,t-settle)) if use_ik else sample(gait,max(0,t-settle))
                if 'paddle' in gait or 'trajectory' in gait:
                    max_step=paddle_slew_rad_s*control_dt
                    targets={n:previous_targets[n]+max(-max_step,min(max_step,v-previous_targets[n])) for n,v in targets.items()}
                previous_targets=dict(targets)
                endpoint=data.ctrl.copy()
                for name,aid in zip(JOINTS,aids):endpoint[aid]=targets[name]
                timed_reference.command(endpoint,t,control_dt,data.actuator_length.copy())
                next_control+=control_dt
            data.ctrl[:]=timed_reference.value(t+model.opt.timestep)
            observer.set_timed_reference(timed_reference.endpoint,timed_reference.slope,reference_mode)
            if stall and no_load:
                # Conservative symmetric linear torque-speed envelope; not a
                # measured servo controller or continuous thermal rating.
                limits=stall*np.maximum(0.,1.-np.abs(data.actuator_velocity[aids])/no_load)
                model.actuator_forcerange[aids,0]=-limits
                model.actuator_forcerange[aids,1]=limits
            if disabled_motor:
                ai=aids[JOINTS.index(disabled_motor)];model.actuator_gainprm[ai,:]=0;model.actuator_biasprm[ai,:]=0
            if environment=='wind':data.xfrc_applied[base,1]=.8*math.sin(2*t)
            if pulses:
                data.xfrc_applied[base,:]=0.
                if environment=='wind':data.xfrc_applied[base,1]=.8*math.sin(2*t)
                for start_time,length,wrench in pulses:
                    if start_time<=t<start_time+length:data.xfrc_applied[base,:]+=wrench
            mujoco.mj_step(model,data);mujoco.mj_forward(model,data)
            if observer is not None:observer.step(model,data)
            joint_min=np.minimum(joint_min,data.qpos[qids]);joint_max=np.maximum(joint_max,data.qpos[qids])
            foot_values=[]
            for leg,p in passive_feet.items():
                normal=data.xmat[p['bid']].reshape(3,3)@p['normal']
                tilt=math.degrees(math.acos(float(np.clip(-normal[2],-1.,1.))))
                angle=float(data.qpos[p['qid']]);torque=float(data.qfrc_actuator[p['vid']]);stats=foot_stats[leg]
                stats['maximum_sole_tilt_deg']=max(stats['maximum_sole_tilt_deg'],tilt)
                stats['inverted_steps']+=int(normal[2]>=0.)
                if data.time>=settle:
                    stats['maximum_motion_sole_tilt_deg']=max(stats['maximum_motion_sole_tilt_deg'],tilt)
                    stats['inverted_motion_steps']+=int(normal[2]>=0.)
                stats['minimum_pin_angle_rad']=min(stats['minimum_pin_angle_rad'],angle)
                stats['maximum_pin_angle_rad']=max(stats['maximum_pin_angle_rad'],angle)
                stats['maximum_actuator_torque_Nm']=max(stats['maximum_actuator_torque_Nm'],abs(torque))
                foot_values.extend([angle,tilt,*normal,torque])
            for name,jid,qid in zip(JOINTS,ids,qids):
                if name in limit_margins:
                    limit_margins[name]=min(limit_margins[name],float(data.qpos[qid]-model.jnt_range[jid,0]),float(model.jnt_range[jid,1]-data.qpos[qid]))
            com=data.subtree_com[base].copy()
            if data.time>=settle:
                if start is None:start=(float(data.time),com.copy())
                if base_start is None:base_start=data.xpos[base].copy()
                if heading_start is None:heading_start=math.atan2(data.xmat[base,3],data.xmat[base,0])
                heading=math.atan2(data.xmat[base,3],data.xmat[base,0])
                if previous_heading is not None:
                    change=heading-previous_heading
                    unwrapped_heading+=math.atan2(math.sin(change),math.cos(change))
                previous_heading=heading;max_heading_error=max(max_heading_error,abs(unwrapped_heading))
                max_tilt=max(max_tilt,math.acos(float(np.clip(data.xmat[base,8],-1.,1.))))
                base_end=data.xpos[base].copy()
                end=(float(data.time),com.copy())
                cycle=int((data.time-start[0]+1e-9)/period)
                if cycle>completed_cycles:
                    completed_cycles=cycle
                    cycle_end=(float(data.time),com.copy(),base_end.copy())
                energy+=float(np.sum(np.abs(data.actuator_force[aids]*data.actuator_velocity[aids])))*model.opt.timestep
                impact=max(impact,float(np.linalg.norm(data.qfrc_constraint[vids])))
                ground_force=0.
                foot_force={leg:0. for leg in passive_feet}
                for ci in range(data.ncon):
                    contact=data.contact[ci]
                    if model.geom_bodyid[contact.geom1]==0 or model.geom_bodyid[contact.geom2]==0:
                        force=np.zeros(6);mujoco.mj_contactForce(model,data,ci,force)
                        ground_force+=max(0.,float(force[0]))
                        for geom in (contact.geom1,contact.geom2):
                            leg=foot_geom_to_leg.get(geom)
                            if leg is not None:foot_force[leg]+=max(0.,float(force[0]))
                for leg,force in foot_force.items():
                    stats=foot_contact[leg];stats['motion_steps']+=1
                    stats['loaded_motion_steps']+=int(force>=stats['loaded_threshold_N'])
                    stats['unloaded_motion_steps']+=int(force<stats['loaded_threshold_N'])
                    stats['peak_normal_force_N']=max(stats['peak_normal_force_N'],force)
                if lift_tracker:lift_tracker.update(float(data.time),foot_force)
                contact_peak=max(contact_peak,ground_force)
                fallen=fallen or data.xpos[base,2]<profile.get('fall_height_m',initial_height*.4) or data.xmat[base,8]<math.cos(math.radians(65))
            if data.time>=next_log:
                rows.append([float(data.time),*com,*data.qpos[qids],*data.qvel[vids],*data.qfrc_actuator[vids]])
                if passive_feet:foot_rows.append([float(data.time),*foot_values])
                if passive_feet and data.time>=settle:foot_contact_rows.append([float(data.time),*foot_force.values()])
                if lift_tracker and data.time>=settle:
                    lift_rows.append([float(data.time)]+[value for leg in passive_feet for value in (lift_tracker.last[leg]['clearance_m'],lift_tracker.last[leg]['normal_force_N'],int(lift_tracker.last[leg]['airborne']))])
                next_log+=.02
            if renderer and data.time>=next_frame:
                camera.lookat[:]=data.xpos[base];renderer.update_scene(data,camera=camera)
                frame=renderer.render()
                annotated=Image.fromarray(frame);draw=ImageDraw.Draw(annotated)
                dx=float(com[0]-start[1][0]) if start is not None else 0.
                draw.rectangle((12,12,640,61),fill=(20,25,32))
                draw.text((22,21),f'ME193 CAD simulation | t = {data.time:.2f} s | centroid dx = {dx:+.3f} m',fill='white')
                draw.text((22,40),'World ruler ticks: 0.10 m | displacement measured after settling',fill=(190,205,220))
                frame=np.asarray(annotated);writer.append_data(frame)
                if len(frames)<6 and data.time>=len(frames)*duration/6:
                    imageio.imwrite(path/f'frame_{len(frames):02d}.png',frame);frames.append(str(path/f'frame_{len(frames):02d}.png'))
                next_frame+=1/30
    finally:
        if writer:writer.close()
        if renderer:renderer.close()
    if start is None or end[0]<=start[0]:raise ValueError('Trial needs at least two measured physics steps')
    elapsed=end[0]-start[0];delta=end[1]-start[1]
    result=dict(model_id=gait['model_id'],provisional=gait['model_id']=='me193-provisional-v1',hardware_validated=False,simulator='MuJoCo',simulator_version=mujoco.__version__,
                asset_sha256=asset_hashes,pad_friction=pad_friction or {},peak_ground_contact_force_N=contact_peak,
                passive_foot_initialization=profile.get('passive_foot_initialization','cad_zero'),
                initial_sole_clearance_m=initial_sole_clearance_m,initial_clearance_before_m=initial_clearance_before,
                base_initial_translation_m=base_initial_translation.tolist(),
                foot_orientation=foot_stats,feet_never_inverted=all(not s['initial_inverted'] and s['inverted_steps']==0 for s in foot_stats.values()) if foot_stats else None,
                foot_contact=foot_contact,
                foot_lift=lift_tracker.finish() if lift_tracker else None,
                profile_sha256=hashlib.sha256(profile_path.read_bytes()).hexdigest() if profile_path.exists() else None,
                runner_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                paddle_slew_rad_s=paddle_slew_rad_s if 'paddle' in gait or 'trajectory' in gait else None,
                actuator_envelope='symmetric_linear_estimate' if stall and no_load else 'constant_torque_limit',
                model_sha256=hashlib.sha256(xml.encode()).hexdigest(),duration_s=duration,settle_s=settle,
                measured_interval_s=elapsed,centroid_start_m=start[1].tolist(),centroid_end_m=end[1].tolist(),
                forward_displacement_m=float(delta[0]),speed_m_s=float(delta[0]/elapsed),speed_cm_s=float(100*delta[0]/elapsed),
                lateral_displacement_m=float(delta[1]),absolute_mechanical_work_J=energy,
                base_forward_displacement_m=float(base_end[0]-base_start[0]),
                maximum_body_tilt_deg=math.degrees(max_tilt),
                joint_limit_margins_rad=limit_margins,
                joint_position_ranges_rad={n:[float(lo),float(hi)] for n,lo,hi in zip(JOINTS,joint_min,joint_max)},
                minimum_joint_limit_margin_rad=min(limit_margins.values()) if limit_margins else None,
                maximum_heading_error_deg=math.degrees(max_heading_error),
                unwrapped_heading_change_deg=math.degrees(unwrapped_heading),
                final_heading_change_deg=math.degrees(math.atan2(math.sin(math.atan2(data.xmat[base,3],data.xmat[base,0])-heading_start),math.cos(math.atan2(data.xmat[base,3],data.xmat[base,0])-heading_start))),
                completed_gait_cycles=completed_cycles,
                control_period_s=period,phase_aligned_end_time_s=cycle_end[0] if cycle_end else None,
                phase_alignment_tolerance_s=float(model.opt.timestep),
                phase_aligned_speed_m_s=float((cycle_end[1][0]-start[1][0])/(cycle_end[0]-start[0])) if cycle_end else None,
                phase_aligned_base_speed_m_s=float((cycle_end[2][0]-base_start[0])/(cycle_end[0]-start[0])) if cycle_end else None,
                peak_joint_constraint_norm_Nm=impact,fallen=bool(fallen),environment=environment,disabled_motor=disabled_motor,
                control='cartesian_ik' if use_ik else ('cartesian_keyframes' if 'trajectory' in gait else ('front_paddle' if 'paddle' in gait else 'sinusoidal')),sample_rate_hz=50)
    if observer is not None:result['stability']=observer.finish()
    if control_interval_s is not None:result['target_control_interval_s']=control_interval_s
    result['timed_command_hypothesis']=reference_mode
    result['timed_reference_sha256']=hashlib.sha256(Path(__file__).with_name('timed_reference.py').read_bytes()).hexdigest()
    result['timed_command_note']='Internal reference hypothesis only; unchanged gains, force envelope and model. Previous studies remain held-endpoint simulations.'
    if pulses:result['force_pulses']=force_pulses
    if path:
        (path/'metrics.json').write_text(json.dumps(result,indent=2)+'\n');(path/'gait.json').write_text(json.dumps(gait,indent=2)+'\n')
        headers=['time_s','com_x_m','com_y_m','com_z_m']+[n+'_rad' for n in JOINTS]+[n+'_rad_s' for n in JOINTS]+[n+'_Nm' for n in JOINTS]
        with (path/'telemetry.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(headers);w.writerows(rows)
        if passive_feet:
            with (path/'foot_telemetry.csv').open('w',newline='') as f:
                w=csv.writer(f);w.writerow(['time_s']+[leg+'_'+field for leg in passive_feet for field in ('pin_rad','sole_tilt_deg','sole_normal_x','sole_normal_y','sole_normal_z','actuator_Nm')]);w.writerows(foot_rows)
            with (path/'foot_contact.csv').open('w',newline='') as f:
                w=csv.writer(f);w.writerow(['time_s']+[leg+'_normal_force_N' for leg in passive_feet]);w.writerows(foot_contact_rows)
            if lift_tracker:
                with (path/'foot_clearance.csv').open('w',newline='') as f:
                    w=csv.writer(f);w.writerow(['time_s']+[leg+'_'+field for leg in passive_feet for field in ('clearance_m','normal_force_N','airborne')]);w.writerows(lift_rows)
        plot_trial(np.array(rows),path)
    return result

def plot_trial(rows,path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    fig,ax=plt.subplots(3,1,figsize=(11,8),sharex=True)
    for group,label in enumerate(('Joint angle (rad)','Joint velocity (rad/s)','Actuator torque (Nm)')):
        for j,name in enumerate(JOINTS[:8]):ax[group].plot(rows[:,0],rows[:,4+group*10+j],label=name,lw=.9)
        ax[group].set_ylabel(label);ax[group].grid(alpha=.2)
    ax[0].legend(ncol=4,fontsize=8);ax[2].set_xlabel('Time (s)');fig.tight_layout();fig.savefig(path/'motor_telemetry.png',dpi=150);plt.close(fig)
    fig,ax=plt.subplots(figsize=(9,4))
    for j,name in enumerate(('x','y','z')):ax.plot(rows[:,0],rows[:,1+j],label=name)
    ax.set(xlabel='Time (s)',ylabel='Whole-robot centroid (m)');ax.legend();ax.grid(alpha=.2);fig.tight_layout();fig.savefig(path/'centroid.png',dpi=150);plt.close(fig)

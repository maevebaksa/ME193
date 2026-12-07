"""Deterministic MuJoCo trials with genuine physics measurements and optional video."""
from pathlib import Path
import csv
import hashlib
import json
import math
import xml.etree.ElementTree as ET
import numpy as np
from me193.shared import validate_gait
from .gaits import sample, ik_targets
from .model import JOINTS

def run_trial(gait, model_path='models/robot.xml', duration=8., settle=1., record_dir=None,
              environment='flat', disabled_motor=None, use_ik=False, video=False):
    import mujoco
    gait=validate_gait(gait)
    if set(gait['joints'])!=set(JOINTS):raise ValueError('Gait must contain exactly the configured simulator joints')
    if duration<=settle or settle<0:raise ValueError('duration must exceed nonnegative settle time')
    if environment not in ('flat','obstacles','wind'):raise ValueError('Unknown environment')
    if disabled_motor is not None and disabled_motor not in JOINTS:raise ValueError('Unknown motor')
    xml=Path(model_path).read_text()
    if ET.fromstring(xml).get('model')!=gait['model_id']:raise ValueError('Gait model_id does not match the simulator model')
    if environment=='obstacles':
        xml=xml.replace('</worldbody>','<geom name="obstacle" type="box" pos=".5 0 .025" size=".025 .4 .025" rgba=".9 .3 .2 1"/></worldbody>')
    model=mujoco.MjModel.from_xml_string(xml);data=mujoco.MjData(model)
    ids=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n) for n in JOINTS]
    if min(ids)<0:raise ValueError('Model joint mapping differs from gait joint names')
    qids=[int(model.jnt_qposadr[i]) for i in ids];vids=[int(model.jnt_dofadr[i]) for i in ids]
    aids=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_ACTUATOR,n) for n in JOINTS]
    if min(aids)<0:raise ValueError('Model must supply named position actuators')
    base=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'base')
    target=ik_targets(0) if use_ik else sample(gait,0)
    for name,qid,aid in zip(JOINTS,qids,aids):data.qpos[qid]=target[name];data.ctrl[aid]=target[name]
    mujoco.mj_forward(model,data)
    renderer=None;writer=None;frames=[];rows=[];start=None;end=None;energy=0.;impact=0.;fallen=False
    path=Path(record_dir) if record_dir else None
    if path:path.mkdir(parents=True,exist_ok=True)
    if video and path:
        import imageio.v2 as imageio
        renderer=mujoco.Renderer(model,height=640,width=960)
        writer=imageio.get_writer(str(path/'gait.mp4'),fps=30,codec='libx264',quality=8)
        camera=mujoco.MjvCamera();camera.azimuth=135;camera.elevation=-23;camera.distance=1.0
    next_frame=0.;next_log=0.
    try:
        for _ in range(int(math.ceil(duration/model.opt.timestep))):
            t=float(data.time)
            targets=ik_targets(max(0,t-settle)) if use_ik else sample(gait,max(0,t-settle))
            for name,aid in zip(JOINTS,aids):data.ctrl[aid]=targets[name]
            if disabled_motor:
                ai=aids[JOINTS.index(disabled_motor)];model.actuator_gainprm[ai,:]=0;model.actuator_biasprm[ai,:]=0
            if environment=='wind':data.xfrc_applied[base,1]=.8*math.sin(2*t)
            mujoco.mj_step(model,data);mujoco.mj_forward(model,data)
            com=data.subtree_com[base].copy()
            if data.time>=settle:
                if start is None:start=(float(data.time),com.copy())
                end=(float(data.time),com.copy())
                energy+=float(np.sum(np.abs(data.actuator_force[aids]*data.qvel[vids])))*model.opt.timestep
                impact=max(impact,float(np.linalg.norm(data.qfrc_constraint[vids])))
                fallen=fallen or data.xpos[base,2]<.08
            if data.time>=next_log:
                rows.append([float(data.time),*com,*data.qpos[qids],*data.qvel[vids],*data.actuator_force[aids]])
                next_log+=.02
            if renderer and data.time>=next_frame:
                camera.lookat[:]=data.xpos[base];renderer.update_scene(data,camera=camera)
                frame=renderer.render();writer.append_data(frame)
                if len(frames)<6 and data.time>=len(frames)*duration/6:
                    imageio.imwrite(path/f'frame_{len(frames):02d}.png',frame);frames.append(str(path/f'frame_{len(frames):02d}.png'))
                next_frame+=1/30
    finally:
        if writer:writer.close()
        if renderer:renderer.close()
    elapsed=end[0]-start[0];delta=end[1]-start[1]
    result=dict(model_id=gait['model_id'],provisional=True,simulator='MuJoCo',simulator_version=mujoco.__version__,
                model_sha256=hashlib.sha256(xml.encode()).hexdigest(),duration_s=duration,settle_s=settle,
                measured_interval_s=elapsed,centroid_start_m=start[1].tolist(),centroid_end_m=end[1].tolist(),
                forward_displacement_m=float(delta[0]),speed_m_s=float(delta[0]/elapsed),speed_cm_s=float(100*delta[0]/elapsed),
                lateral_displacement_m=float(delta[1]),absolute_mechanical_work_J=energy,
                peak_joint_constraint_norm_Nm=impact,fallen=bool(fallen),environment=environment,disabled_motor=disabled_motor,
                control='cartesian_ik' if use_ik else 'sinusoidal',sample_rate_hz=50)
    if path:
        (path/'metrics.json').write_text(json.dumps(result,indent=2)+'\n');(path/'gait.json').write_text(json.dumps(gait,indent=2)+'\n')
        headers=['time_s','com_x_m','com_y_m','com_z_m']+[n+'_rad' for n in JOINTS]+[n+'_rad_s' for n in JOINTS]+[n+'_Nm' for n in JOINTS]
        with (path/'telemetry.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(headers);w.writerows(rows)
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

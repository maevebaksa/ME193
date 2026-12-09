"""Offline CAD-mesh comparison of physical servo reference hypotheses.

No hardware access or simulation stepping. Joint/foot-stop violations are
reported, never silently accepted as safe or physically reachable.
"""
import json
import hashlib
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/'.sim-deps'))
import numpy as np
import mujoco
from PIL import Image,ImageDraw,ImageFont
from me193.robot.standing import standing_pose
from me193.shared import sample_gait
from me193.robot.runtime import RobotRuntime

LEGS=('fl','fr','rl','rr')


def wrap(x):return (x+math.pi)%(2*math.pi)-math.pi


def cad_pose(profile,physical,hypothesis):
    result={n:physical.get(n,0.) for n in ('arm_l','arm_r')}
    for leg in LEGS:
        item=profile['legs'][leg];upper=item['knee_vector_m'];lower=item['toe_vector_m']
        alpha=math.atan2(upper[2],upper[0]);beta=math.atan2(lower[2],lower[0])
        h=physical[leg+'_hip'];k=physical[leg+'_knee']
        side=-1 if hypothesis!='A' and leg.startswith('r') else 1
        desired_upper=-h if side==1 else -math.pi+h
        relative=-side*k*(1 if hypothesis!='C' else -1)
        result[leg+'_hip']=wrap(alpha-desired_upper)
        result[leg+'_knee']=wrap((beta-alpha)-relative)
        result[leg+'_foot_pin']=wrap(-result[leg+'_hip']-result[leg+'_knee'])
    return result


def mesh_vertices(model,data,gid):
    mesh=int(model.geom_dataid[gid]);start=int(model.mesh_vertadr[mesh]);n=int(model.mesh_vertnum[mesh])
    return model.mesh_vert[start:start+n]@data.geom_xmat[gid].reshape(3,3).T+data.geom_xpos[gid]


def correct_rear_reference(profile,physical):
    """Offline candidate only: reflect the intended rear path into local-outward coordinates."""
    result=dict(physical)
    for leg in ('rl','rr'):
        item=profile['legs'][leg];a=math.hypot(item['knee_vector_m'][0],item['knee_vector_m'][2]);b=math.hypot(item['toe_vector_m'][0],item['toe_vector_m'][2])
        h=physical[leg+'_hip'];k=physical[leg+'_knee']
        x=a*math.cos(h)+b*math.cos(h+k);down=a*math.sin(h)+b*math.sin(h+k)
        result[leg+'_hip']=math.atan2(down,-x)-math.atan2(b*math.sin(k),a+b*math.cos(k))
    return result


def main():
    out=ROOT/'artifacts/physical_pose_audit';out.mkdir(parents=True,exist_ok=True)
    source=ROOT/'models/cad_clearance/robot.xml'
    profile=json.loads((source.parent/'profile.json').read_text())
    config=json.loads((ROOT/'configs/robot-forward120.json').read_text())
    archive=ROOT/'gaits/archive-forward120-global-x'
    gait=json.loads((archive/'four-leg-fast.json').read_text())
    corrected_gait=json.loads((ROOT/'gaits/forward120/four-leg-fast.json').read_text())
    model=mujoco.MjModel.from_xml_path(str(source));data=mujoco.MjData(model)
    feet={l:mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,l+'_foot') for l in LEGS}
    base=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'base')
    base_geoms=[g for g in range(model.ngeom) if model.geom_bodyid[g]==base and model.geom_type[g]==mujoco.mjtGeom.mjGEOM_MESH]
    root_addr=int(model.jnt_qposadr[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,'root')])
    renderer=mujoco.Renderer(model,height=600,width=900)
    option=mujoco.MjvOption();option.geomgroup[3]=0
    metrics={'source_model':str(source.relative_to(ROOT)),'mode':'static mj_forward only; no dynamics or live hardware',
        'runtime_audit_config':{'model_id':config['model_id'],'gait_speed_scale':config.get('gait_speed_scale',1.),'directions':{n:j['direction'] for n,j in config['joints'].items()}},
        'source_sha256':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [source,source.parent/'profile.json',ROOT/'me193/robot/runtime.py',archive/'four-leg-fast.json',ROOT/'gaits/forward120/four-leg-fast.json']},
        'hypotheses':{'A':'All legs use chassis-forward +X; positive knee folds farther downward',
                      'B':'Front reference +X, rear reference -X (locally outward); knees fold underneath',
                      'C':'Outward hip reference, opposite knee bending sign'},
        'limitations':['Original CAD geometry/limits retained; exceeding them is explicitly reported.',
                      'Knee/bracket validity means the precomputed CAD joint-stop intervals; no new exact BRep collision scan was performed. MuJoCo collision proxies are reported separately.',
                      'Passive feet set ideally sole-down without torque; foot-stop violations mean this orientation is not reachable in the CAD bracket.',
                      'No physical stability/torque/contact-force claim; v4 mass is historical and not used for dynamics.',
                      'Floor translated by root height to put the lowest foot mesh on z=0; belly penetration remains visible.'],
        'poses':{}}
    try:
        jobs=[(f'stand_{h}',h,standing_pose(config)) for h in ('A','B','C')]
        jobs += [(f'gait_B_{i:02d}','B',sample_gait(gait,phase/gait['frequency_hz'])) for i,phase in enumerate((0,.25,.5,.75))]
        jobs += [(f'corrected_B_{i:02d}','B',sample_gait(corrected_gait,phase/corrected_gait['frequency_hz'])) for i,phase in enumerate((0,.25,.5,.75))]
        for name,hypothesis,physical in jobs:
            mujoco.mj_resetData(model,data);q=cad_pose(profile,physical,hypothesis)
            violations=[]
            for joint,value in q.items():
                jid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,joint)
                data.qpos[model.jnt_qposadr[jid]]=value
                if model.jnt_limited[jid] and not model.jnt_range[jid,0]<=value<=model.jnt_range[jid,1]:
                    violations.append({'joint':joint,'degrees':math.degrees(value),'allowed_degrees':np.degrees(model.jnt_range[jid]).tolist()})
            mujoco.mj_forward(model,data)
            bottom=min(float(mesh_vertices(model,data,g).min(axis=0)[2]) for g in feet.values())
            data.qpos[root_addr+2]-=bottom;mujoco.mj_forward(model,data)
            soles={l:float(mesh_vertices(model,data,g)[:,2].min()) for l,g in feet.items()}
            body_bottom=min(float(mesh_vertices(model,data,g)[:,2].min()) for g in base_geoms)
            pins={l:data.site(l+'_toe').xpos.tolist() for l in LEGS}
            contacts=[]
            for c in data.contact:
                if c.dist<-.0001:
                    contacts.append({'geom1':mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,int(c.geom1)),
                                     'geom2':mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,int(c.geom2)),'penetration_m':float(-c.dist)})
            metrics['poses'][name]={'hypothesis':hypothesis,'physical_joint_degrees':{k:math.degrees(v) for k,v in physical.items()},
                'cad_joint_degrees':{k:math.degrees(v) for k,v in q.items()},'joint_or_bracket_limit_violations':violations,
                'lowest_foot_mesh_z_m':soles,'body_visual_mesh_bottom_z_m':body_bottom,
                'base_origin_height_m':float(data.xpos[base,2]),'foot_pin_world_m':pins,
                'collision_proxy_penetrations':contacts,'validity':'NOT validated; static rendering only'}
            for view,azimuth,elevation in [('side',90,-4),('oblique',135,-24)]:
                camera=mujoco.MjvCamera();camera.azimuth=azimuth;camera.elevation=elevation;camera.distance=1.05
                camera.lookat[:]=[0,0,max(.06,float(data.xpos[base,2])+.025)]
                renderer.update_scene(data,camera=camera,scene_option=option)
                Image.fromarray(renderer.render()).save(out/f'{name}_{view}.png')
    finally:renderer.close()
    metrics['rear_reference_error']={}
    for i,phase in enumerate((0,.25,.5,.75)):
        physical=sample_gait(gait,phase/gait['frequency_hz'])
        row={}
        for leg in ('rl','rr'):
            item=profile['legs'][leg];a=math.hypot(item['knee_vector_m'][0],item['knee_vector_m'][2]);b=math.hypot(item['toe_vector_m'][0],item['toe_vector_m'][2])
            h=physical[leg+'_hip'];k=physical[leg+'_knee'];x=a*math.cos(h)+b*math.cos(h+k)
            row[leg]={'intended_relative_x_m':x,'if_rear_reference_is_outward_actual_relative_x_m':-x,'signed_error_m':-2*x}
        metrics['rear_reference_error'][str(phase)]=row
    source_gait=json.loads((ROOT/'gaits/cad-clearance/four-leg-fast.json').read_text())
    errors=[]
    for i in range(1000):
        t=i/1000/gait['frequency_hz'];original=sample_gait(source_gait,t)
        candidate=cad_pose(profile,sample_gait(corrected_gait,t),'B')
        errors += [abs(wrap(candidate[n]-original[n])) for n in original if n not in ('arm_l','arm_r')]
    metrics['offline_corrected_B_max_CAD_angle_error_rad_vs_original_gait']=max(errors)
    def fk_from_physical(q,leg):
        item=profile['legs'][leg];a=math.hypot(item['knee_vector_m'][0],item['knee_vector_m'][2]);b=math.hypot(item['toe_vector_m'][0],item['toe_vector_m'][2])
        h=q[leg+'_hip'];k=q[leg+'_knee'];side=1 if leg.startswith('f') else -1
        return np.array(item['hip_origin_m'])+np.array([side*(a*math.cos(h)+b*math.cos(h+k)),item['knee_vector_m'][1]+item['toe_vector_m'][1],-a*math.sin(h)-b*math.sin(h+k)])
    def fk_cad(q,leg):
        item=profile['legs'][leg];u=item['knee_vector_m'];v=item['toe_vector_m'];h=q[leg+'_hip'];k=q[leg+'_knee']
        return np.array(item['hip_origin_m'])+np.array([u[0]*math.cos(h)+u[2]*math.sin(h)+v[0]*math.cos(h+k)+v[2]*math.sin(h+k),u[1]+v[1],-u[0]*math.sin(h)+u[2]*math.cos(h)-v[0]*math.sin(h+k)+v[2]*math.cos(h+k)])
    metrics['all_gait_audit']={}
    for choice in ('four-leg-fast','four-leg-speed','manual-baseline'):
        src=json.loads((ROOT/f'gaits/cad-clearance/{choice}.json').read_text())
        old=json.loads((archive/f'{choice}.json').read_text())
        new=json.loads((ROOT/f'gaits/forward120/{choice}.json').read_text())
        item={'old_rear_max_foot_position_error_m':0.,'corrected_max_foot_position_error_m':0.,'old_frames_with_CAD_limit_violations':0,'corrected_frames_with_CAD_limit_violations':0,'samples':1000}
        target_min_z={l:1. for l in LEGS}
        for i in range(1000):
            t=i/1000/src['frequency_hz'];desired=sample_gait(src,t)
            for label,g in [('old',old),('corrected',new)]:
                q=sample_gait(g,t);mapped=cad_pose(profile,q,'B');invalid=False
                for leg in LEGS:
                    err=float(np.linalg.norm(fk_from_physical(q,leg)-fk_cad(desired,leg)))
                    if label=='corrected':item['corrected_max_foot_position_error_m']=max(item['corrected_max_foot_position_error_m'],err)
                    elif leg.startswith('r'):item['old_rear_max_foot_position_error_m']=max(item['old_rear_max_foot_position_error_m'],err)
                for joint,value in mapped.items():
                    jid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,joint)
                    if model.jnt_limited[jid] and not model.jnt_range[jid,0]-1e-10<=value<=model.jnt_range[jid,1]+1e-10:invalid=True
                item[label+'_frames_with_CAD_limit_violations']+=int(invalid)
                if label=='corrected':
                    for leg in LEGS:target_min_z[leg]=min(target_min_z[leg],float(fk_from_physical(q,leg)[2]))
        clock=[0.];runtime=RobotRuntime(config,[new],clock=lambda:clock[0]);runtime.dispatch('arm',{});runtime.dispatch('home',{});runtime.tick()
        for j in range(1,252):
            clock[0]=j*.02;runtime.last_seen=clock[0];runtime.tick()
        if runtime.stand_in_progress:raise AssertionError('Stand did not finish before the audit movement')
        start_time=clock[0]
        runtime.dispatch('manual',{'forward':1.})
        min_z={l:1. for l in LEGS};max_z={l:-1. for l in LEGS}
        for i in range(1,251):
            clock[0]=start_time+i*.02;runtime.last_seen=clock[0];runtime.tick()
            for leg in LEGS:
                z=float(fk_from_physical(runtime.hardware.positions,leg)[2]);min_z[leg]=min(min_z[leg],z);max_z[leg]=max(max_z[leg],z)
        item['corrected_runtime_first_5s_from_Home_pin_z_range_m']={l:[min_z[l],max_z[l]] for l in LEGS}
        item['whole_cycle_target_min_pin_z_m']=target_min_z
        item['extra_transition_depth_beyond_target_envelope_mm']={l:max(0.,target_min_z[l]-min_z[l])*1000 for l in LEGS}
        item['transition_note']='Actual outward-v2 config at .25 speed, hips direction -1 and knees +1; waits for Stand guard to finish, then executes actual current runtime foot-space slew. No physical contact/dynamics.'
        metrics['all_gait_audit'][choice]=item
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2)+'\n',encoding='utf-8')
    try:font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',22)
    except OSError:font=ImageFont.load_default()
    canvas=Image.new('RGB',(1800,1320),'#101820');draw=ImageDraw.Draw(canvas)
    short={'A':'Shared chassis-forward reference','B':'Local outward reference, knees underneath','C':'Local outward reference, opposite knee sign'}
    for row,hypothesis in enumerate(('A','B','C')):
        for col,view in enumerate(('side','oblique')):
            image=Image.open(out/f'stand_{hypothesis}_{view}.png').resize((900,400))
            canvas.paste(image,(col*900,row*440+40));draw.text((col*900+12,row*440+8),f'{hypothesis}: {short[hypothesis]} | {view}',font=font,fill='white')
    canvas.save(out/'stand_hypotheses.png')
    frames=Image.new('RGB',(1800,880),'#101820');draw=ImageDraw.Draw(frames)
    for i,phase in enumerate((0,.25,.5,.75)):
        frames.paste(Image.open(out/f'gait_B_{i:02d}_oblique.png').resize((900,400)),((i%2)*900,(i//2)*440+40))
        draw.text(((i%2)*900+12,(i//2)*440+8),f'B: current gait phase {phase:.2f} (not corrected for rear outward reference)',font=font,fill='white')
    frames.save(out/'gait_B_sequence.png')
    for i,phase in enumerate((0,.25,.5,.75)):
        frames.paste(Image.open(out/f'corrected_B_{i:02d}_oblique.png').resize((900,400)),((i%2)*900,(i//2)*440+40))
        draw.rectangle(((i%2)*900,(i//2)*440,(i%2)*900+900,(i//2)*440+39),fill='#101820')
        draw.text(((i%2)*900+12,(i//2)*440+8),f'Offline corrected rear reference | phase {phase:.2f}',font=font,fill='white')
    frames.save(out/'corrected_B_sequence.png')
    frames.save(out/'corrected_gait_sequence.png')
    print(json.dumps({'output':str(out),'stand_summary':{h:{k:metrics['poses']['stand_'+h][k] for k in ('body_visual_mesh_bottom_z_m','joint_or_bracket_limit_violations')} for h in ('A','B','C')}}))


if __name__=='__main__':main()

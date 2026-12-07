"""Headless rear/side detail of final physically replayed free feet (no model edits)."""
import sys,json,math,hashlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np,mujoco,imageio.v2 as imageio
from me193.sim.gaits import sample
from me193.sim.model import JOINTS
out=Path('artifacts/cad_quadruped_bracket');g=json.loads((out/'finalist.json').read_text());p=json.loads(Path('models/cad_bracket/profile.json').read_text());cap=g['metadata']['target_slew_rad_s'];m=mujoco.MjModel.from_xml_path('models/cad_bracket/robot.xml');d=mujoco.MjData(m)
ids=[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)for n in JOINTS];qids=[m.jnt_qposadr[i]for i in ids];aids=[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_ACTUATOR,n)for n in JOINTS];target=sample(g,0)
for n,q,a in zip(JOINTS,qids,aids):d.qpos[q]=target[n];d.ctrl[a]=target[n]
for leg in ('fl','fr','rl','rr'):
 j=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,leg+'_foot_pin');d.qpos[m.jnt_qposadr[j]]=-target[leg+'_hip']-target[leg+'_knee']
mujoco.mj_forward(m,d);previous=dict(target);spec=p['actuator'];stall=spec['torque_limit_nm'];speed=spec['speed_limit_rad_s']
for _ in range(round(10/m.opt.timestep)):
 raw=sample(g,max(0,d.time-5));target={n:previous[n]+np.clip(v-previous[n],-cap*m.opt.timestep,cap*m.opt.timestep)for n,v in raw.items()};previous=target
 for n,a in zip(JOINTS,aids):d.ctrl[a]=target[n]
 limits=stall*np.maximum(0,1-np.abs(d.actuator_velocity[aids])/speed);m.actuator_forcerange[aids,0]=-limits;m.actuator_forcerange[aids,1]=limits;mujoco.mj_step(m,d);mujoco.mj_forward(m,d)
soles={};normals={}
for leg in ('fl','fr','rl','rr'):
 b=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,leg+'_pad');R=d.xmat[b].reshape(3,3);soles[leg]=d.xpos[b]+R@np.array([0,0,-.0185]);normals[leg]=R@np.array([0,0,-1.])
r=mujoco.Renderer(m,height=800,width=1200);opt=mujoco.MjvOption();opt.geomgroup[3]=0;opt.sitegroup[0]=0
try:
 for name,az in [('rear_foot_detail',0),('side_foot_detail',90)]:
  cam=mujoco.MjvCamera();cam.azimuth=az;cam.elevation=-12;cam.distance=.65;cam.lookat[:]=(soles['rl']+soles['rr'])/2+np.array([0,0,.06]);r.update_scene(d,camera=cam,scene_option=opt)
  for leg in ('rl','rr'):
   geom=r.scene.geoms[r.scene.ngeom];mujoco.mjv_initGeom(geom,mujoco.mjtGeom.mjGEOM_ARROW,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array([1.,.2,.15,1.]));arrow=soles[leg]+np.array([0,.035 if leg.endswith('l') else -.035,.03]);mujoco.mjv_connector(geom,mujoco.mjtGeom.mjGEOM_ARROW,.002,arrow,arrow+normals[leg]*.025);r.scene.ngeom+=1
  imageio.imwrite(out/(name+'.png'),r.render())
finally:r.close()
(out/'foot_detail_provenance.json').write_text(json.dumps(dict(time_s=float(d.time),target_slew_rad_s=cap,settle_s=5,model_id=g['model_id'],sole_normals_world={k:v.tolist()for k,v in normals.items()},caption='Red arrows, offset beside each foot for visibility, show outward sole normals; purely visual scene overlays, no model force or geometry changes.'),indent=2),encoding='utf8')

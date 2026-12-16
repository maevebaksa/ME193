"""Simulation only. Run python -m scripts.inverted_trot --video --audit.

Default assumes no canopy. --shell keeps it for interference diagnosis only.
The audit checks plates and optionally canopy against moving meshes at 10 Hz
for the first walking cycle. These surface hits do not generate forces.
Requires fixed tips in artifacts/tonight and VTK for --audit.
"""
import argparse
import json
import math
from scripts.bare_leg_sim import (LEGS, ROOT, TimedReference, build_model,
    collision_floor, mujoco, np, rebuild_contact_constraints, to_cad)
from scripts.build_inverted import pose, build


def remove_shell(m):
    """Subtract the 350 g canopy using the v5 CAD mass properties."""
    parts = json.loads((ROOT/'models/cad_mass_v5/manifest.json').read_text())['components']
    shell = next(c for c in parts if c['id']=='part_072')
    b = m.body('base')
    mass = b.mass[0]-shell['mass_kg']
    pos = np.array(shell['com_robot_m'])
    center = (b.mass[0]*b.ipos-shell['mass_kg']*pos)/mass
    rot = np.empty(9)
    mujoco.mju_quat2Mat(rot,b.iquat)
    R = rot.reshape(3,3)
    inertia = R@np.diag(b.inertia)@R.T-shell['inertia_com_kg_m2']
    delta = center-pos
    inertia -= mass*shell['mass_kg']/b.mass[0]*(delta@delta*np.eye(3)-np.outer(delta,delta))
    values, axes = np.linalg.eigh(inertia)
    if np.linalg.det(axes)<0: axes[:,0] *= -1
    b.mass[0],b.ipos[:],b.inertia[:] = mass,center,values
    mujoco.mju_mat2Quat(b.iquat,axes.ravel())
    m.geom('part_072_visual').rgba[3] = 0
    mujoco.mj_setConst(m,mujoco.MjData(m))



def clearance(m):
    """Check triangle intersections, including parent-child pairs omitted by MuJoCo."""
    from vtkmodules.vtkCommonCore import vtkPoints
    from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkPolyData
    from vtkmodules.vtkCommonMath import vtkMatrix4x4
    from vtkmodules.vtkFiltersModeling import vtkCollisionDetectionFilter
    from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

    meshes, matrices = {}, {}
    for g in range(m.ngeom):
        if m.geom_group[g]!=1: continue
        idx = m.geom_dataid[g]
        a,b = m.mesh_vertadr[idx],m.mesh_faceadr[idx]
        points = vtkPoints()
        points.SetData(numpy_to_vtk(m.mesh_vert[a:a+m.mesh_vertnum[idx]],deep=True))
        faces = m.mesh_face[b:b+m.mesh_facenum[idx]]
        cells = vtkCellArray()
        cells.SetData(3,numpy_to_vtkIdTypeArray(faces.flatten().astype(np.int64),deep=True))
        mesh = vtkPolyData()
        mesh.SetPoints(points)
        mesh.SetPolys(cells)
        meshes[g],matrices[g] = mesh,vtkMatrix4x4()
    checks = {}
    for n in (0,1,72):
        if n==72 and not m.geom('part_072_visual').rgba[3]: continue
        a = m.geom(f'part_{n:03}_visual').id
        for b in meshes:
            if m.geom_bodyid[b]==m.body('base').id: continue
            test = vtkCollisionDetectionFilter()
            for i,g in enumerate((a,b)):
                test.SetInputData(i,meshes[g])
                test.SetMatrix(i,matrices[g])
            test.SetCollisionModeToFirstContact()
            checks[a,b] = test

    def check(d):
        bounds = {}
        for g,mat in matrices.items():
            transform = np.eye(4)
            transform[:3,:3] = d.geom_xmat[g].reshape(3,3)
            transform[:3,3] = d.geom_xpos[g]
            center = d.geom_xpos[g]+transform[:3,:3]@m.geom_aabb[g,:3]
            extent = abs(transform[:3,:3])@m.geom_aabb[g,3:]
            bounds[g] = center-extent,center+extent
            mat.DeepCopy(transform.ravel())
        for (a,b),test in checks.items():
            if np.any(bounds[a][0]>bounds[b][1]) or np.any(bounds[b][0]>bounds[a][1]):
                continue
            test.Update()
            if test.GetNumberOfContacts():
                key = m.geom(a).name+' / '+m.geom(b).name
                check.hits[key] = check.hits.get(key,0)+1
    check.hits = {}
    return check



def simulate(period=.9, cycles=6, mu=.6, front_mu=None, video=False, audit=False, shell=False, original=False, replay=False, imu=False, turn=None, backward=False, scale=1., trace=None, gains=None, filtered=None, knee_trace=None, load_trace=None, strict=False, play_deg=0., save=True, **shape):
    shape = dict({'depth':285,'center':60,'stroke':50,'lift':10},**shape)
    shape['smooth'] = not original
    if turn:
        if turn not in ('left','right') or not replay or original:
            raise ValueError('Use --turn left/right with --replay')
        shape['pivot'] = True
    if backward and (turn or not replay):
        raise ValueError('Backward requires a walk with --replay')
    if play_deg < 0 or not math.isfinite(play_deg):
        raise ValueError("Expected nonnegative finite backlash")
    nominal = period
    if replay:
        from scripts.trot_replay import Replay
        from scripts.build_inverted import fast, traction, tight_turn, wide
        gait = build(period=period,**shape)
        from scripts.build_inverted import high_step_gaits, tucked, demo_gaits
        for installed in (fast(), traction(), tight_turn(), wide(), tucked(), *high_step_gaits(), *demo_gaits()):
            if gait['trajectory'] == installed['trajectory']:
                gait = installed
                break
        controller = Replay(gait,scale)
        if strict:
            controller.runtime.tracking.mode = "strict"
        if turn:
            controller.runtime.dispatch('manual',{'turn':-1 if turn=='left' else 1})
        if backward:
            controller.runtime.dispatch('manual',{'forward':-1})
        period /= scale
    if imu:
        if not replay:
            raise ValueError('IMU requires --replay')
        from me193.robot.imu import Reader, Complementary
        sensor = Reader([1,-2,-3])
        controller.runtime.imu = sensor
        controller.runtime.config['imu_level'] = True
        filt = Complementary()
        previous = np.zeros(3)
    m,p,_ = build_model(tip_dir=ROOT/'artifacts/tonight')
    if not shell: remove_shell(m)
    if gains:
        kp,kd = gains
        m.actuator_gainprm[:,0] = kp
        m.actuator_biasprm[:,1:3] = [-kp,-kd]
    d = mujoco.MjData(m)
    frames = [pose(i/100,**shape) for i in range(100)]
    names = list(frames[0])
    ids = np.array([m.actuator(n).id for n in names])
    fr = names.index("fr_knee")
    joints = m.actuator_trnid[ids,0]
    qs,vs = m.jnt_qposadr[joints],m.jnt_dofadr[joints]
    # Map the nominal hardware limits continuously across the CAD angle wrap.
    zero = to_cad(p,dict.fromkeys(names,0.))
    cfg = json.loads((ROOT/'configs/robot-forward120.json').read_text())['joints']
    signs = np.array([-1 if n.startswith('r') else 1 for n in names])
    origin = np.array([zero[n] for n in names])
    for n,j,a,s in zip(names,joints,ids,signs):
        if n.startswith('arm'): continue
        limits = sorted(zero[n]+s*cfg[n][key] for key in ('min_rad','max_rad'))
        m.jnt_range[j] = m.actuator_ctrlrange[a] = limits

    def command(phase):
        if replay and phase>0:
            actual = dict(zip(names,(d.qpos[qs]-origin)*signs))
            q = controller(phase*period,actual)
        else:
            q = pose(phase,**shape)
        values = origin + signs*np.array([q[n] for n in names])
        if np.any(values<m.jnt_range[joints,0]) or np.any(values>m.jnt_range[joints,1]):
            raise ValueError('Outside nominal travel')
        return values

    d.qpos[3:7] = [0,1,0,0]
    d.ctrl[ids] = d.qpos[qs] = command(0)
    # Approximate lost travel on reversal at each leg joint. This is
    # command hysteresis, not a second dynamic body or a torque model.
    transmitted = d.ctrl[ids].copy()
    half_gap = np.array([0. if n.startswith('arm') else math.radians(play_deg)/2 for n in names])
    tips = {m.geom(l+'_shank_contact').id for l in LEGS}
    fl_tip = m.geom("fl_shank_contact").id
    fr_tip = m.geom("fr_shank_contact").id
    front = {m.geom(l+'_shank_contact').id for l in ('fl','fr')}
    impulse = np.zeros(2)
    sliding = np.zeros(2)
    jac = np.zeros((3,m.nv))
    force = np.zeros(6)
    floor = m.geom('ground').id
    friction = {g:front_mu if g in front and front_mu is not None else mu for g in tips}
    for g in tips: m.geom_friction[g,0] = friction[g]
    mujoco.mj_forward(m,d)
    d.qpos[2] += .002-collision_floor(m,d)
    ref = TimedReference(d.ctrl[ids].copy(),mode='previous_reference')
    stall,speed = (p['actuator'][key] for key in ('torque_limit_nm','speed_limit_rad_s'))
    base = m.body('base').id
    out = ROOT/'artifacts/inverted_trot'/('original' if original else 'D')/str(scale)/('shell_on' if shell else 'shell_off')
    out = out / ('replay' if replay else 'ideal') / f"{nominal}-{shape['depth']}-{shape['center']}-{shape['stroke']}-{shape['lift']}"
    if shape.get('shift') or shape.get('front_cut'):
        out = out/f"shift{shape.get('shift',0)}-cut{shape.get('front_cut',0)}"
    if shape.get('high_step'):
        out = out/f"high-inside{shape.get('inside',1.)}"
    if turn:
        out = out/turn
    if backward:
        out = out/'backward'
    if play_deg: out = out/f"play-{play_deg}"
    out.mkdir(exist_ok=True,parents=True)
    if imu:
        out = out/'imu'
        out.mkdir(exist_ok=True)
    if video:
        import imageio.v2 as imageio
        renderer = mujoco.Renderer(m,height=480,width=720)
        writer = imageio.get_writer(str(out/'walk.mp4'),fps=25,codec='libx264',quality=8)
        camera = mujoco.MjvCamera()
        camera.azimuth,camera.elevation,camera.distance = 115,-14,1.13
        opt = mujoco.MjvOption()
        opt.geomgroup[3] = 0
    if audit: check = clearance(m)
    yaw = []
    saturated = 0
    tilt,roll,height,torque = [],[],[],[]
    contacts = set()
    settle = 1000
    for i in range(settle+round(period*cycles*1000)):
        t = max(0,i-settle)/1000
        if imu and i%10 == 0:
            # Synthetic IMU at the floating base origin, no sensor noise.
            specific = (d.qvel[:3]-previous)/.01 - m.opt.gravity
            previous = d.qvel[:3].copy()
            acc = d.xmat[base].reshape(3,3).T @ specific
            sensor.sample = filt.update((i-settle)/1000, sensor.transform(acc), sensor.transform(d.qvel[3:6]))
            if filtered is not None and i>=settle:
                filtered.append((t, *(np.degrees(sensor.sample[1:]) if sensor.sample else (np.nan,np.nan)), math.degrees(d.qvel[3])))
        if i%20 == 0: ref.command(command(t/period),d.time,.02,d.qpos[qs])
        target = ref.value(d.time)
        if play_deg:
            transmitted = np.clip(transmitted,target-half_gap,target+half_gap)
            target = transmitted
        d.ctrl[ids] = target
        limits = stall*np.maximum(0.,1.-np.abs(d.qvel[vs])/speed)
        m.actuator_forcerange[ids,0] = -limits
        m.actuator_forcerange[ids,1] = limits
        mujoco.mj_step1(m,d)
        for c in d.contact:
            pair = {c.geom1,c.geom2}
            if floor in pair and tips & pair: c.friction[:2] = friction[next(iter(tips & pair))]
            else: contacts.add(tuple(m.geom(g).name for g in sorted(pair)))
        if d.ncon: rebuild_contact_constraints(m,d)
        mujoco.mj_step2(m,d)
        if i<settle: continue
        # Sample post-solve normal load and tangential contact velocity.
        # Weight by force to exclude swinging feet and grazing contacts.
        if i%5 == 0:
            fr_load = fl_load = 0.
            for ci,c in enumerate(d.contact):
                tip = c.geom2 if c.geom1==floor else c.geom1 if c.geom2==floor else -1
                if tip not in tips: continue
                mujoco.mj_contactForce(m,d,ci,force)
                mujoco.mj_jac(m,d,jac,None,c.pos,m.geom_bodyid[tip])
                if tip == fl_tip: fl_load += force[0]
                if tip == fr_tip: fr_load += force[0]
                group = 0 if tip in front else 1
                impulse[group] += force[0]*.005
                sliding[group] += force[0]*.005*np.linalg.norm(jac[:2]@d.qvel)
            if load_trace is not None:
                phase = controller.runtime.phase_time/nominal if replay else t/period
                load_trace.append((t,(phase+.5)%1,fr_load,fl_load))
        if i==settle: start = d.subtree_com[base].copy()
        yaw.append(math.atan2(d.xmat[base,3],d.xmat[base,0]))
        tilt.append(math.degrees(math.acos(np.clip(-d.xmat[base,8],-1,1))))
        roll.append(math.degrees(math.atan2(-d.xmat[base,7],-d.xmat[base,8])))
        if trace is not None and (i-settle)%10 == 0:
            pitch = math.degrees(math.asin(np.clip(-d.xmat[base,6], -1, 1)))
            trace.append((t, roll[-1], pitch, math.degrees(d.qvel[3])))
        height.append(d.xpos[base,2])
        if knee_trace is not None:
            knee_trace.append((d.actuator_force[ids[fr]],d.ctrl[ids[fr]]-d.qpos[qs[fr]],d.qvel[vs[fr]]))
        torque.append(abs(d.actuator_force[ids]).max())
        saturated += int(np.any((limits>0)&(abs(d.actuator_force[ids])>=limits-1e-6)))
        if audit and (i-settle)%100==0 and t<period: check(d)
        if video and i%40==0:
            camera.lookat[:] = d.xpos[base]
            camera.lookat[2] -= .12
            renderer.update_scene(d,camera=camera,scene_option=opt)
            # Fixed world grid, 100 mm squares.
            scene = renderer.scene
            for k in range(-10,21):
                for xy in ([k/10,0],[.5,k/10]):
                    geom = scene.geoms[scene.ngeom]
                    size = [.0007,1.,.0002] if xy[1]==0 and xy[0]==k/10 else [1.5,.0007,.0002]
                    mujoco.mjv_initGeom(geom,mujoco.mjtGeom.mjGEOM_BOX,np.array(size),
                                        np.array([*xy,.0001]),np.eye(3).ravel(),
                                        np.array([.29,.35,.42,1.],dtype=np.float32))
                    scene.ngeom += 1
            writer.append_data(renderer.render())
    if video:
        writer.close()
        renderer.close()
    dx,dy,_ = (d.subtree_com[base]-start)*100
    result = dict(shell=shell,mass_kg=m.body_mass.sum(),shape_mm=shape,period=period,cycles=cycles,mu=mu,forward_cm=dx,cm_s=dx/(period*cycles),
                  drift_cm=dy,peak_tilt=max(tilt),roll_range=[min(roll),max(roll)],
                  mean_base_mm=np.mean(height)*1000,peak_Nm=max(torque),contacts=sorted(contacts),
                  angle_deg={n:list(map(math.degrees,[min(q[n] for q in frames),max(q[n] for q in frames)]))
                             for n in ('fl_hip','fl_knee')})
    if turn:
        heading = np.degrees(np.unwrap(yaw))
        result.update(turn=turn,yaw_deg=float(heading[-1]-heading[0]))
    result['front_mu'] = front_mu
    result['front_load_pct'] = 100*impulse[0]/max(1e-9,impulse.sum())
    result['slip_cm_s'] = (100*sliding/np.maximum(impulse,1e-9)).tolist()
    result['imu'] = imu
    result['torque_limited_fraction'] = saturated/len(tilt)
    if replay:
        result['tracking_min'] = controller.low
        result['cycles_executed'] = abs(controller.runtime.phase_time)/nominal
    if audit: result['audit_interval_s'] = 0.1
    if audit: result['audit_duration_s'] = period
    if audit: result['surface_hits'] = check.hits
    suffix = '' if front_mu is None else f'-front{front_mu}'
    if play_deg:
        result.update(play_deg=play_deg)
    if not save: return result
    (out/f'metrics_{mu}{suffix}.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result),flush=True)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    for key,val in dict(depth=285,center=60,stroke=50,lift=10,period=.9,mu=.6,cycles=6).items():
        parser.add_argument('--'+key,type=type(val),default=val)
    for key in ('video','audit','shell','original','replay','imu','backward'): parser.add_argument('--'+key,action='store_true')
    parser.add_argument('--play-deg',type=float,default=0.,help='Full reversal play per leg joint')
    parser.add_argument('--front-mu',type=float)
    parser.add_argument('--front-cut',type=float,default=0)
    parser.add_argument('--shift',type=float,default=0)
    parser.add_argument('--turn',choices=['left','right'])
    parser.add_argument('--scale',type=float,default=1.)
    parser.add_argument('--high-step',action='store_true')
    parser.add_argument('--inside',type=float,default=1.)
    simulate(**vars(parser.parse_args()))



"""Build CAD-derived link frames, inertias and both simulator/exchange models.

Joint locations come from shaft cylinder surfaces; grouping is explicitly audited
in manifest.json. This does not invent calibrated servo zeros or travel limits.
"""
from pathlib import Path
import json,math,hashlib
import xml.etree.ElementTree as ET
import numpy as np
import trimesh

R=np.array([[-1.,0,0],[0,0,1],[0,1,0]])
def vec(x):return ' '.join(f'{float(v):.12g}' for v in x)
def build(source='artifacts/cad_inspection/assembly.json',out='models/cad_passive',passive_feet=True,foot_stop_scan=None,knee_clearance_scan=None):
    src=Path(source);out=Path(out);out.mkdir(parents=True,exist_ok=True);(out/'meshes').mkdir(exist_ok=True)
    a=json.loads(src.read_text());cs=a['components'];masses=json.loads(Path('configs/component_masses.json').read_text())
    links={'base':{'origin':np.zeros(3),'parent':None,'components':[]}}
    # The four leg assembly occurrences are mapped by geometric front/left,
    # never by a guessed order of PRODUCT definitions.
    groups=[('fl',32,35,38,41),('rl',42,45,48,51),('rr',52,55,58,61),('fr',62,65,68,71),('arm',73,76,79,None)]
    profile=dict(model_id='me193-cad-v1',cad_derived=True,provisional=False,physical_parameters_estimated=True,
                 units='SI',cad_to_robot_rotation=R.tolist(),joints={},legs={},home_pose={},
                 foot_geoms={leg:leg+'_foot' for leg in ('fl','fr','rl','rr')},foot_sites={leg:leg+'_toe' for leg in ('fl','fr','rl','rr')},
                 assumptions=['Joint q=0 reproduces imported CAD assembly pose; not servo electrical zero.',
                 'Uniform effective density within each CAD solid approximates infill inertia.',
                 'Printed shell volume is clipped surface-area times thickness estimate; print orientation unavailable.',
                 'Servo54g distributed over its three CAD pieces by solid volume; external accessories need weighing.',
                 'All hinge axes use common robot +Y even when CAD shaft face direction is reversed.'])
    owner={i:'base' for i in range(len(cs))};servo_groups=[]
    for name,start,hiphorn,kneehorn,foot in groups:
        anchors=[]
        for idx in (hiphorn,kneehorn):
            cylinders=[c for c in cs[idx]['cylinders'] if abs(c['radius_mm']-10)<1e-5]
            if not cylinders:raise ValueError('Missing shaft surface')
            p=np.array(cylinders[0]['origin_mm']);p[2]=cs[idx-1]['com_mm'][2]
            anchors.append(R@p*.001)
        upper=name+'_upper';lower=name+'_lower';hj='arm_l' if name=='arm' else name+'_hip';kj='arm_r' if name=='arm' else name+'_knee'
        links[upper]=dict(origin=anchors[0],parent='base',joint=hj,components=[])
        links[lower]=dict(origin=anchors[1],parent=upper,joint=kj,components=[])
        # Stators are attached to base at hip, distal leg at knee. Horns and
        # opposed support couplers attach to the connecting upper bracket.
        for idx in (start,start+1,start+3,start+4,start+6):owner[idx]=upper
        owner[start+2]='base';owner[start+5]=lower;owner[start+7]='base'
        for idx in range(start+8,(start+10 if name!='arm' else 85)):owner[idx]=lower
        servo_groups.extend([(start+1,start+2,start+3),(start+4,start+5,start+6)])
        for joint,limit in ((hj,.7 if name=='arm' else .8),(kj,.7 if name=='arm' else 1.)):
            profile['joints'][joint]=dict(neutral_rad=0.,direction=-1,min_rad=-limit,max_rad=limit,axis=[0,1,0],
                                          calibration_status='assumed_conservative_about_CAD_pose_not_hardware_verified')
            profile['home_pose'][joint]=0.
        if foot is not None:
            # Centroid of CAD foot, plus its lowest point for ground clearance.
            p=R@np.array(cs[foot]['com_mm'])*.001
            profile['legs'][name]=dict(hip_joint=hj,knee_joint=kj,hip_origin_m=anchors[0].tolist(),
                knee_vector_m=(anchors[1]-anchors[0]).tolist(),toe_vector_m=(p-anchors[1]).tolist(),
                foot_component=cs[foot]['id'],upper_length_m=float(np.linalg.norm(anchors[1]-anchors[0])),
                lower_length_m=float(np.linalg.norm(p-anchors[1])),locomotion=name.startswith('f'))
    if passive_feet:
        profile['model_id']='me193-cad-passive-v2'
        profile['passive_joints']={}
        profile['ik_endpoint']='foot_pin_center'
        profile['foot_centroid_sites']={leg:leg+'_foot_centroid' for leg in profile['legs']}
        profile['assumptions'].append('User confirms free foot pins. Continuous hinge has no invented angular stops; damping0.001Nm s/rad is numerical, unmeasured. Foot-to-shank interference is not modeled.')
        for leg,item in profile['legs'].items():
            foot=next(c for c in cs if c['id']==item['foot_component'])
            bore=next(c for c in foot['cylinders'] if abs(c['radius_mm']-4)<1e-5)
            point=np.array(bore['origin_mm']);point[2]=foot['com_mm'][2]
            anchor=R@point*.001;lower=leg+'_lower';name=leg+'_pad';joint=leg+'_foot_pin'
            links[name]=dict(origin=anchor,parent=lower,joint=joint,passive=True,components=[])
            owner[cs.index(foot)]=name
            item['locomotion']=True
            item['nominal_foot_centroid_vector_m']=item['toe_vector_m']
            item['toe_vector_m']=(anchor-links[lower]['origin']).tolist()
            item['pin_origin_robot_m']=anchor.tolist()
            item['foot_centroid_from_pin_m']=(R@np.array(foot['com_mm'])*.001-anchor).tolist()
            item['lower_length_m']=float(np.linalg.norm(anchor-links[lower]['origin']))
            profile['passive_joints'][joint]=dict(axis=[0,1,0],limited=False,damping_Nm_s_rad=.001,stiffness=0.,frictionloss_Nm=0.,source_component=foot['id'],source_bore_radius_mm=4.,origin_robot_m=anchor.tolist())
    if foot_stop_scan is not None:
        if not passive_feet:raise ValueError('CAD foot stops require passive feet')
        scan_path=Path(foot_stop_scan);scan=json.loads(scan_path.read_text(encoding='utf8'))
        profile['model_id']='me193-cad-bracket-v3'
        profile['passive_foot_initialization']='sole_down'
        profile['foot_stop_scan']=str(scan_path)
        profile['foot_stop_scan_sha256']=hashlib.sha256(scan_path.read_bytes()).hexdigest()
        profile['assumptions']=[a for a in profile['assumptions'] if not a.startswith('User confirms free foot pins.')]
        profile['assumptions'].append('Passive angular stops derive from exact STEP foot-shank intersection, threshold0.01mm3. Numerical damping0.001Nm s/rad remains unmeasured. No orientation controller.')
        profile['contact_scenario']='all_grippy_estimated_mu_0.8'
        for leg,item in profile['legs'].items():
            r=scan[leg];bounds=sorted(math.radians(b['clear_deg']) for b in r['bounds'])
            if r['neutral_overlap_mm3']>.01 or any(b['blocked_deg'] is None for b in r['bounds']):raise ValueError('Foot stop scan has no valid bounded neutral interval')
            spec=profile['passive_joints'][leg+'_foot_pin'];spec.update(limited=True,min_rad=bounds[0],max_rad=bounds[1],limit_basis='Exact CAD BRep intersection foot against adjacent lower-leg bracket; ideal geometry, not manufactured tolerance')
            item.update(sole_normal_local=[0,0,-1],sole_plane_offset_m=-.0185)
    if knee_clearance_scan is not None:
        if foot_stop_scan is None:raise ValueError('Knee clearance variant requires the passive-foot bracket scan')
        scan_path=Path(knee_clearance_scan);scan=json.loads(scan_path.read_text(encoding='utf8'))
        if set(scan['legs'])!=set(profile['legs']):raise ValueError('Knee clearance scan must contain all four legs')
        if scan['step_sha256']!=hashlib.sha256(Path('cad/me193robot.STEP').read_bytes()).hexdigest():raise ValueError('Knee scan STEP source hash mismatch')
        profile['model_id']='me193-cad-clearance-v4'
        profile['knee_clearance_scan']=str(scan_path)
        profile['knee_clearance_scan_sha256']=hashlib.sha256(scan_path.read_bytes()).hexdigest()
        profile['assumptions'].append('Knee motion is restricted to the clear-side CAD upper/lower-link interference interval within the original assumed +/-1rad envelope. Unblocked scan endpoints remain assumed limits, not CAD hard stops. No manufacturing clearance guard band is inferred.')
        profile['assumptions'].append('MuJoCo joint-limit constraints approximate forbidden CAD interference numerically; this does not add detailed upper/lower collision meshes or validate other robot self-collisions. Joint stop force must be audited in candidate qualification.')
        for leg,result in scan['legs'].items():
            threshold=float(result['threshold_mm3'])
            if not math.isfinite(threshold) or threshold<=0 or result['neutral_overlap_mm3']>threshold:raise ValueError('Invalid knee scan neutral/threshold')
            for group,link in (('upper_components',leg+'_upper'),('lower_components',leg+'_lower')):
                for component in result[group]:
                    index=next(i for i,c in enumerate(cs) if c['id']==component)
                    if owner[index]!=link:raise ValueError('Knee scan component ownership mismatch: '+component)
            bounds=sorted(result['bounds'],key=lambda b:b['clear_rad'])
            if len(bounds)!=2 or {b['sign'] for b in bounds}!={-1,1}:raise ValueError('Knee scan requires both directions')
            lo,hi=[float(b['clear_rad']) for b in bounds]
            if not (-1<=lo<0<hi<=1):raise ValueError('Knee clearance outside conservative scan envelope')
            for b in bounds:
                if not math.isfinite(b['clear_overlap_mm3']) or b['clear_overlap_mm3']>threshold:raise ValueError('Knee bound is not on clear side')
                if b['blocked_rad'] is not None and (b['blocked_overlap_mm3']<=threshold or b['sign']*(b['blocked_rad']-b['clear_rad'])<=0):raise ValueError('Invalid knee interference bracket')
            profile['joints'][leg+'_knee'].update(min_rad=lo,max_rad=hi,
                calibration_status='CAD_interference_constrained_inside_assumed_servo_envelope_not_hardware_calibrated',
                limit_basis='Clear-side exact BRep adjacent upper/lower interference; unblocked +/-1rad endpoints remain assumed',
                clearance_threshold_mm3=threshold,clearance_bounds=bounds)
    owner[85]=None
    categories={0:'pla',1:'pla',2:'diminus_dc6v_air_pump',3:'yynmos_4',4:'battery',5:'zk_jva_12kx',30:'buslinker_v2_2',31:'solenoid_0520f_6v',72:'pla'}
    allocated={}
    def distribute(indices,key):
        total=masses['components'][key]['mass_kg'];volume=sum(cs[i]['volume_mm3'] for i in indices)
        for i in indices:allocated[i]=(total*cs[i]['volume_mm3']/volume,key)
    distribute(range(6,11),'adafruit_lsm6dsox_lis3mdl_4517');distribute(range(11,30),'raspberry_pi_4_model_b')
    for indices in servo_groups:distribute(indices,'lx16a')
    for i,c in enumerate(cs):
        c['owner_link']=owner[i];c['included_robot']=owner[i] is not None
        if owner[i] is None:c.update(mass_kg=0.,mass_basis='external golfball; excluded from robot');continue
        category=categories.get(i,'soft_gripper_tpe' if c['name']=='pnunet' else 'pla')
        if i in allocated:mass,category=allocated[i];basis='one purchased assembly mass allocated by CAD solid volume'
        elif category in masses['components']:mass=masses['components'][category]['mass_kg'];basis=masses['components'][category]['mass_status']
        else:
            V=c['volume_mm3'];S=c['surface_mm2']
            if category=='soft_gripper_tpe':mass=V*1.24e-6;basis='user specified100% TPE infill at PLA density1240kg/m3'
            else:
                shell=min(V,S*1.3);material=shell+.4*(V-shell);mass=material*1.24e-6
                c['print_estimate']=dict(cad_solid_volume_mm3=V,surface_area_mm2=S,shell_volume_mm3=shell,
                  effective_shell_thickness_mm=1.3,core_infill=.4,material_volume_mm3=material,
                  mass_range_kg=[(.4*V+.6*min(V,S*1.))*1.17e-6,(.4*V+.6*min(V,S*1.6))*1.24e-6])
                basis='PLA shell+infill estimate;1.3mm mean skin thickness bounded1.0–1.6mm; not slicer-derived'
        c.update(mass_kg=mass,mass_category=category,mass_basis=basis)
        c['com_robot_m']=(R@np.array(c['com_mm'])*.001).tolist()
        # mm5 * (kg/mm3) * (m/mm)^2 => kg m2.
        inertia=R@np.array(c['unit_density_inertia_mm5'])@R.T*(mass/c['volume_mm3'])*1e-6
        c['inertia_com_kg_m2']=inertia.tolist();links[owner[i]]['components'].append(c)
    for name,link in links.items():
        components=link['components'];mass=sum(c['mass_kg'] for c in components);com=sum(c['mass_kg']*np.array(c['com_robot_m']) for c in components)/mass
        inertia=np.zeros((3,3))
        for c in components:
            delta=np.array(c['com_robot_m'])-com;inertia+=np.array(c['inertia_com_kg_m2'])+c['mass_kg']*(np.dot(delta,delta)*np.eye(3)-np.outer(delta,delta))
        link.update(mass=mass,com=com-link['origin'],inertia=inertia)
        for c in components:
            mesh=trimesh.load(src.parent/c['mesh'],process=False);mesh.vertices=np.asarray(mesh.vertices)@R.T-link['origin']
            mesh.export(out/'meshes'/(c['id']+'.stl'));c['link_mesh']='meshes/'+c['id']+'.stl'
    profile['spawn_height_m']=.175;profile['fall_height_m']=.065
    profile['total_mass_kg']=sum(l['mass'] for l in links.values());profile['servo_bus_voltage_v']=6
    profile['actuator']=masses['components']['lx16a']['simulation_actuator_assumption']
    profile['rear_support_pose']={n:0. for n in profile['joints'] if n.startswith(('rl_','rr_'))}
    root=ET.Element('mujoco',model=profile['model_id']);ET.SubElement(root,'compiler',angle='radian',meshdir='meshes',inertiafromgeom='false',fusestatic='false')
    ET.SubElement(root,'option',timestep='.002',gravity='0 0 -9.81',integrator='implicitfast',iterations='80')
    visual=ET.SubElement(root,'visual');ET.SubElement(visual,'global',offwidth='1280',offheight='800')
    ET.SubElement(visual,'headlight',ambient='.4 .4 .4',diffuse='.7 .7 .7')
    default=ET.SubElement(root,'default');ET.SubElement(default,'joint',damping='.06',armature='.001',limited='true')
    ET.SubElement(default,'geom',friction='.6 .01 .001',condim='3',solref='.01 1')
    assets=ET.SubElement(root,'asset')
    world=ET.SubElement(root,'worldbody');ET.SubElement(world,'light',pos='0 -2 3',dir='0 0 -1',diffuse='.9 .9 .9')
    ET.SubElement(world,'geom',name='ground',type='plane',size='0 0 .1',rgba='.18 .22 .28 1')
    urdf=ET.Element('robot',name=profile['model_id']);bodies={};link_report={}
    for name,link in links.items():
        parent=link['parent'];pos=link['origin']-(links[parent]['origin'] if parent else np.array([0,0,-profile['spawn_height_m']]))
        body=ET.SubElement(world if parent is None else bodies[parent],'body',name=name,pos=vec(pos));bodies[name]=body
        ul=ET.SubElement(urdf,'link',name=name)
        if parent is None:ET.SubElement(body,'freejoint',name='root')
        else:
            joint=link['joint'];lim=profile['joints'].get(joint,dict(min_rad=-math.pi,max_rad=math.pi));ET.SubElement(body,'joint',name=joint,axis='0 1 0',range=vec([lim['min_rad'],lim['max_rad']]))
            uj=ET.SubElement(urdf,'joint',name=joint,type='revolute');ET.SubElement(uj,'parent',link=parent);ET.SubElement(uj,'child',link=name);ET.SubElement(uj,'origin',xyz=vec(pos),rpy='0 0 0');ET.SubElement(uj,'axis',xyz='0 1 0');ET.SubElement(uj,'limit',lower=str(lim['min_rad']),upper=str(lim['max_rad']),effort='1.4709975',velocity='5.8177642');ET.SubElement(uj,'dynamics',damping='.06')
        if link.get('passive'):
            j=body.find('joint');j.attrib.pop('range',None);j.set('limited','false');j.set('damping','.001');j.set('armature','0');j.set('stiffness','0');j.set('frictionloss','0')
            uj.set('type','continuous');uj.remove(uj.find('limit'));uj.find('dynamics').set('damping','.001')
            spec=profile['passive_joints'][joint]
            if spec['limited']:
                j.set('limited','true');j.set('range',vec([spec['min_rad'],spec['max_rad']]))
                uj.set('type','revolute');ET.SubElement(uj,'limit',lower=str(spec['min_rad']),upper=str(spec['max_rad']),effort='0',velocity='1000')
        I=link['inertia'];ET.SubElement(body,'inertial',pos=vec(link['com']),mass=str(link['mass']),fullinertia=vec([I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]]))
        ui=ET.SubElement(ul,'inertial');ET.SubElement(ui,'origin',xyz=vec(link['com']));ET.SubElement(ui,'mass',value=str(link['mass']));ET.SubElement(ui,'inertia',ixx=str(I[0,0]),iyy=str(I[1,1]),izz=str(I[2,2]),ixy=str(I[0,1]),ixz=str(I[0,2]),iyz=str(I[1,2]))
        for c in link['components']:
            ET.SubElement(assets,'mesh',name=c['id'],file=c['id']+'.stl')
            color='.12 .65 .7 1' if c['mass_category']=='pla' else ('.95 .55 .16 1' if c['name']=='pnunet' else '.24 .27 .32 1')
            ET.SubElement(body,'geom',name=c['id']+'_visual',type='mesh',mesh=c['id'],contype='0',conaffinity='0',group='1',rgba=color)
            uv=ET.SubElement(ul,'visual',name=c['id']);ET.SubElement(ET.SubElement(uv,'geometry'),'mesh',filename=c['link_mesh']);mat=ET.SubElement(uv,'material',name=c['mass_category']);ET.SubElement(mat,'color',rgba=color)
        # Simple conservative collision proxies preserve hollow cosmetic CAD as visuals.
        collisions=[]
        if name=='base':collisions=[('base_collision','box',np.array([0,0,.07]),np.array([.084,.128,.07]),None)]
        elif name.endswith('upper'):
            child=links[name.replace('upper','lower')];v=child['origin']-link['origin'];collisions=[(name+'_collision','box',v/2,np.array([max(abs(v[0])/2,.01),.024,.009]),None)]
        elif name=='arm_lower':
            v=np.array([.14,0,.01]);collisions=[('arm_collision','box',v/2,np.array([.07,.04,.025]),None)]
        elif not passive_feet or name.endswith('_pad'):
            leg=name[:2];foot=next(c for c in link['components'] if c['name']=='foot');p=np.array(foot['com_robot_m'])-link['origin'];collisions=[(leg+'_foot','mesh',np.zeros(3),None,foot['id'])]
            ET.SubElement(body,'site',name=leg+('_foot_centroid' if passive_feet else '_toe'),pos=vec(p),size='.004',rgba='1 .2 .1 1')
        if passive_feet and name.endswith('_lower') and name!='arm_lower':
            leg=name[:2];ET.SubElement(body,'site',name=leg+'_toe',pos=vec(profile['legs'][leg]['toe_vector_m']),size='.004',rgba='1 .2 .1 1')
        for cname,kind,p,size,mesh in collisions:
            attr=dict(name=cname,type=kind,pos=vec(p),group='3',rgba='.3 .5 .9 .25')
            if mesh:attr['mesh']=mesh
            else:attr['size']=vec(size)
            if cname.endswith('_foot'):
                attr['friction']='.8 .005 .0001' if foot_stop_scan is not None else ('.8 .01 .001' if cname.startswith('f') else '.25 .01 .001');attr['priority']='1'
            ET.SubElement(body,'geom',**attr)
            uc=ET.SubElement(ul,'collision',name=cname);ET.SubElement(uc,'origin',xyz=vec(p));ug=ET.SubElement(uc,'geometry')
            if mesh:ET.SubElement(ug,'mesh',filename='meshes/'+mesh+'.stl')
            else:ET.SubElement(ug,'box',size=vec(size*2))
        link_report[name]=dict(origin_robot_m=link['origin'].tolist(),parent=parent,joint=link.get('joint'),mass_kg=link['mass'],com_local_m=link['com'].tolist(),inertia_com_kg_m2=I.tolist(),components=[c['id'] for c in link['components']])
    act=ET.SubElement(root,'actuator')
    for joint,p in profile['joints'].items():ET.SubElement(act,'position',name=joint,joint=joint,kp='18',kv='.7',ctrlrange=vec([p['min_rad'],p['max_rad']]),forcerange='-1.4709975 1.4709975')
    ET.indent(root);ET.ElementTree(root).write(out/'robot.xml',encoding='unicode');ET.indent(urdf);ET.ElementTree(urdf).write(out/'robot.urdf',encoding='unicode')
    (out/'profile.json').write_text(json.dumps(profile,indent=2)+'\n')
    manifest=dict(source_step='cad/me193robot.STEP',source_sha256=hashlib.sha256(Path('cad/me193robot.STEP').read_bytes()).hexdigest(),cad_to_robot_rotation=R.tolist(),components=cs,links=link_report,total_mass_kg=profile['total_mass_kg'],servo_count=len(servo_groups),servo_component_groups=[[cs[i]['id'] for i in ids] for ids in servo_groups],excluded_objects=['part_085 golfball'],mass_sources='configs/component_masses.json')
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');print(json.dumps({k:profile[k] for k in ('model_id','total_mass_kg','spawn_height_m')},indent=2))
    return profile

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--variant',choices=('clearance','bracket','free','rigid'),default='bracket')
    parser.add_argument('--out')
    parser.add_argument('--foot-stop-scan',default='artifacts/cad_foot_clearance/clearance_scan.json')
    parser.add_argument('--knee-clearance-scan',default='artifacts/cad_validation/knee_clearance/knee_clearance.json')
    args=parser.parse_args()
    defaults={'clearance':'models/cad_clearance','bracket':'models/cad_bracket','free':'models/cad_passive','rigid':'models/cad'}
    build(out=args.out or defaults[args.variant],passive_feet=args.variant!='rigid',
          foot_stop_scan=args.foot_stop_scan if args.variant in ('bracket','clearance') else None,
          knee_clearance_scan=args.knee_clearance_scan if args.variant=='clearance' else None)

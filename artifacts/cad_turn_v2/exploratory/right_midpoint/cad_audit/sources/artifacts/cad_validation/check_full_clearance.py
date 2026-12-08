"""Independent full articulated CAD clearance sampling; no model changes."""

def main():
    from pathlib import Path
    import json,math
    import numpy as np
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TDocStd import TDocStd_Document
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.TDF import TDF_Label
    from OCP.collections import Sequence_TDF_Label as Seq
    from OCP.TopLoc import TopLoc_Location
    from OCP.gp import gp_Trsf,gp_Ax1,gp_Pnt,gp_Dir
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepTools import BRepTools
    from OCP.BRep import BRep_Builder
    from OCP.TopoDS import TopoDS_Shape
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_Box
    import argparse,hashlib
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--gait',default='artifacts/cad_quadruped_bracket/finalist.json');parser.add_argument('--out',default='artifacts/cad_lift_search/arm_geometry_scan');parser.add_argument('--arm',type=float,nargs=2);parser.add_argument('--phase-samples',type=int,default=12);parser.add_argument('--trial-dir');parser.add_argument('--skip-knee-pairs',action='store_true');parser.add_argument('--resume',action='store_true');args=parser.parse_args()
    if not 4<=args.phase_samples<=96:raise ValueError('phase-samples must be4..96')
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    previous=[]
    if args.resume:
        prior=json.loads((out/'entry_clearance.json').read_text())
        assert prior['source_sha256']==hashlib.sha256(Path(args.gait).read_bytes()).hexdigest()
        assert prior['phase_samples']==args.phase_samples and prior['trial_dir']==args.trial_dir
        assert prior['overlap_threshold_mm3']==.01
        assert bool(prior['excluded_pairs']['other_pairs_excluded'])==args.skip_knee_pairs
        previous=prior['samples']
    manifest=json.loads(Path('models/cad_bracket/manifest.json').read_text());profile=json.loads(Path('models/cad_bracket/profile.json').read_text());gait=json.loads(Path(args.gait).read_text());initial=dict(gait['trajectory']['frames'][0]['positions']);R=np.array(manifest['cad_to_robot_rotation']);components=manifest['components']
    assert hashlib.sha256(Path('cad/me193robot.STEP').read_bytes()).hexdigest()==manifest['source_sha256']
    cache_dir=Path('artifacts/cad_validation/step_solid_cache');cache_dir.mkdir(exist_ok=True)
    cached_hash=cache_dir/'source_sha256.txt'
    shapes=[]
    if cached_hash.exists() and cached_hash.read_text()==manifest['source_sha256']:
     for i in range(len(components)):
      shape=TopoDS_Shape();assert BRepTools.Read_s(shape,str(cache_dir/(str(i)+'.brep')),BRep_Builder());shapes.append(shape)
    else:
     doc=TDocStd_Document(TCollection_ExtendedString('arm clearance'));reader=STEPCAFControl_Reader();reader.ReadFile('cad/me193robot.STEP');reader.Transfer(doc);st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main());roots=Seq();st.GetFreeShapes(roots);shapes=[]
     def walk(label,parent):
      loc=parent.Multiplied(st.GetLocation_s(label));ref=TDF_Label();definition=label
      if st.IsReference_s(label):st.GetReferredShape_s(label,ref);definition=ref
      if st.IsAssembly_s(definition):
       seq=Seq();st.GetComponents_s(definition,seq)
       for i in range(1,seq.Length()+1):walk(seq.Value(i),loc)
      else:
       shape=st.GetShape_s(definition)
       if not shape.IsNull():shapes.append(shape.Moved(loc))
     for i in range(1,roots.Length()+1):walk(roots.Value(i),TopLoc_Location())
     for i,shape in enumerate(shapes):BRepTools.Write_s(shape,str(cache_dir/(str(i)+'.brep')))
     cached_hash.write_text(manifest['source_sha256'])
    assert len(shapes)==len(components)
    arm=[i for i,c in enumerate(components) if c['owner_link'] not in (None,'base')];pairs=[]
    mating_groups=[{int(name.split('_')[1]) for name in group} for group in manifest['servo_component_groups']]
    for i in arm:
     for j,c in enumerate(components):
      if c['owner_link'] is None or c['owner_link']==components[i]['owner_link'] or(j in arm and j<i):continue
      if any({i,j}.issubset(set(group))for group in mating_groups):continue
      if args.skip_knee_pairs and any({components[i]['owner_link'],c['owner_link']}=={leg+'_upper',leg+'_lower'} for leg in ('fl','fr','rl','rr')):continue
      pairs.append((i,j))
    pose_cache={};pair_cache={}
    def posed(angles):
     signature=tuple(sorted(angles.items()))
     if signature in pose_cache:return pose_cache[signature]
     transforms={'base':gp_Trsf()}
     for name,link in manifest['links'].items():
      if name=='base':continue
      joint=link['joint'];q=angles.get(joint,0.)
      if joint.endswith('_foot_pin'):
       leg=joint[:2];q=angles.get(joint,-angles[leg+'_hip']-angles[leg+'_knee'])
      point=R.T@np.array(link['origin_robot_m'])*1000;tr=gp_Trsf();tr.SetRotation(gp_Ax1(gp_Pnt(*point),gp_Dir(0,0,1)),q);transforms[name]=transforms[link['parent']].Multiplied(tr)
     transformed={i:s.Moved(TopLoc_Location(transforms[c['owner_link']]))for i,(s,c)in enumerate(zip(shapes,components))if c['owner_link']is not None};bounds={}
     for i,s in transformed.items():
      b=Bnd_Box();BRepBndLib.Add_s(s,b);bounds[i]=(np.array([b.CornerMin().X(),b.CornerMin().Y(),b.CornerMin().Z()]),np.array([b.CornerMax().X(),b.CornerMax().Y(),b.CornerMax().Z()]))
     hits=[];checked=0
     for i,j in pairs:
      if np.any(bounds[i][1]<bounds[j][0])or np.any(bounds[j][1]<bounds[i][0]):continue
      relative=transforms[components[i]['owner_link']].Inverted().Multiplied(transforms[components[j]['owner_link']]);pair_key=(i,j,tuple(round(relative.Value(r,c),10) for r in range(1,4) for c in range(1,5)))
      if pair_key in pair_cache:
       v=pair_cache[pair_key]
       if v>.01:hits.append(dict(parts=[components[i]['id'],components[j]['id']],names=[components[i]['name'],components[j]['name']],links=[components[i]['owner_link'],components[j]['owner_link']],overlap_mm3=v))
       continue
      op=BRepAlgoAPI_Common(transformed[i],transformed[j]);op.Build()
      if not op.IsDone():raise RuntimeError('CAD intersection failed')
      prop=GProp_GProps();BRepGProp.VolumeProperties_s(op.Shape(),prop);v=max(0.,prop.Mass());checked+=1;pair_cache[pair_key]=v
      if v>.01:hits.append(dict(parts=[components[i]['id'],components[j]['id']],names=[components[i]['name'],components[j]['name']],links=[components[i]['owner_link'],components[j]['owner_link']],overlap_mm3=v))
     pose_cache[signature]=(hits,checked)
     return hits,checked
    results=[];baseline={};arm_names=('arm_l','arm_r');target=dict(zip(arm_names,args.arm)) if args.arm else {n:initial[n]for n in arm_names}
    if any(not -.7<=q<=.7 for q in target.values()):raise ValueError('Arm pose outside configured limits')
    def record(angles,stage,value):
        global_baseline=None
        if len(results)<len(previous):
            old=previous[len(results)]
            assert old['stage']==stage and old['phase_or_fraction']==value and old['all_joint_positions']==angles
            if not results:baseline.update({tuple(h['parts']):h['overlap_mm3']for h in old['hits']})
            results.append(old)
            print('Resumed existing exact pose',stage,value,flush=True)
            return
        hits,checked=posed(angles)
        if not results:baseline.update({tuple(h['parts']):h['overlap_mm3']for h in hits})
        new=[h for h in hits if h['overlap_mm3']>baseline.get(tuple(h['parts']),0.)+.01]
        result=dict(stage=stage,phase_or_fraction=value,arm_pose={n:angles[n]for n in arm_names},all_joint_positions=angles,hits=hits,new_interferences=new,checked_pairs=checked);results.append(result)
        (out/'entry_clearance.json').write_text(json.dumps(dict(model_id=gait['model_id'],geometry_profile_model_id=profile['model_id'],source_gait=args.gait,source_sha256=hashlib.sha256(Path(args.gait).read_bytes()).hexdigest(),trial_dir=args.trial_dir,entry_max_step_rad=.05,phase_samples=args.phase_samples,overlap_threshold_mm3=.01,excluded_pairs=dict(same_rigid_bodies=True,servo_mating_groups=manifest['servo_component_groups'],other_pairs_excluded=('four adjacent upper/lower knee pairs; verified by separate bound scan' if args.skip_knee_pairs else [])),limitation='Discrete exact-solid pose sampling, not continuous swept-volume or manufactured-tolerance certification',samples=results),indent=2),encoding='utf8')
        print(stage,value,'positive-volume pairs',len(hits),'new',new,flush=True)
    record({name:0. for name in initial},'CAD_neutral',0.)
    count=max(1,math.ceil(max(abs(q)for q in target.values())/.05))
    for step in range(count+1):
        fraction=step/count;angles=dict(initial);angles.update({n:q*fraction for n,q in target.items()});record(angles,'entry',fraction)
    frames=gait['trajectory']['frames']
    for i in range(args.phase_samples):
        angles=dict(frames[round(i*len(frames)/args.phase_samples)%len(frames)]['positions']);angles.update(target);record(angles,'commanded_cycle',i/args.phase_samples)
    if args.trial_dir:
        directory=Path(args.trial_dir);telemetry=np.genfromtxt(directory/'telemetry.csv',delimiter=',',names=True);feet=np.genfromtxt(directory/'foot_telemetry.csv',delimiter=',',names=True);metrics=json.loads((directory/'metrics.json').read_text());period=1/gait['frequency_hz'];start=metrics['settle_s']+max(0,metrics['completed_gait_cycles']-1)*period
        for i in range(args.phase_samples):
            time=start+i*period/args.phase_samples;row=telemetry[np.argmin(abs(telemetry['time_s']-time))];foot=feet[np.argmin(abs(feet['time_s']-time))];angles={n:float(row[n+'_rad'])for n in initial}
            angles.update({leg+'_foot_pin':float(foot[leg+'_pin_rad'])for leg in profile['legs']});record(angles,'actual_cycle',i/args.phase_samples)

if __name__=='__main__':main()

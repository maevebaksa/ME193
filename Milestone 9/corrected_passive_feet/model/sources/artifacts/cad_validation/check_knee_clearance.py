"""Independent exact-solid knee clearance bounds inside the nominal travel range."""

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
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_Box
    import argparse,hashlib
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--gait',default='artifacts/cad_quadruped_bracket/finalist.json');parser.add_argument('--out',default='artifacts/cad_lift_search/arm_geometry_scan');parser.add_argument('--arm',type=float,nargs=2);parser.add_argument('--phase-samples',type=int,default=12);parser.add_argument('--trial-dir');args=parser.parse_args()
    if not 4<=args.phase_samples<=96:raise ValueError('phase-samples must be4..96')
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    manifest=json.loads(Path('models/cad_bracket/manifest.json').read_text());profile=json.loads(Path('models/cad_bracket/profile.json').read_text());gait=json.loads(Path(args.gait).read_text());initial=dict(gait['trajectory']['frames'][0]['positions']);R=np.array(manifest['cad_to_robot_rotation']);components=manifest['components']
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
    assert len(shapes)==len(components)
    from OCP.BRepTools import BRepTools
    groups=[set(g) for g in manifest['servo_component_groups']];results={}
    for leg in ('rr','rl','fr','fl'):
     upper=[i for i,c in enumerate(components) if c['owner_link']==leg+'_upper'];lower=[i for i,c in enumerate(components) if c['owner_link']==leg+'_lower']
     pairs=[(i,j) for i in upper for j in lower if not any({components[i]['id'],components[j]['id']}.issubset(g) for g in groups)]
     anchor=R.T@np.array(manifest['links'][leg+'_lower']['origin_robot_m'])*1000;axis=gp_Ax1(gp_Pnt(*anchor),gp_Dir(0,0,1));cache={}
     for i in upper+lower:BRepTools.Write_s(shapes[i],str(out/(components[i]['id']+'.brep')))
     def bounds(shape):
      b=Bnd_Box();BRepBndLib.Add_s(shape,b);return (np.array([b.CornerMin().X(),b.CornerMin().Y(),b.CornerMin().Z()]),np.array([b.CornerMax().X(),b.CornerMax().Y(),b.CornerMax().Z()]))
     fixed_bounds={i:bounds(shapes[i]) for i in upper}
     def overlap(angle):
      key=round(angle,10)
      if key not in cache:
       transform=gp_Trsf();transform.SetRotation(axis,angle);moved={j:shapes[j].Moved(TopLoc_Location(transform)) for j in lower};moving_bounds={j:bounds(shape) for j,shape in moved.items()};hits=[];maximum=0.
       for i,j in pairs:
        a,b=fixed_bounds[i],moving_bounds[j]
        if np.any(a[1]<b[0]) or np.any(b[1]<a[0]):continue
        op=BRepAlgoAPI_Common(shapes[i],moved[j]);op.Build()
        if not op.IsDone():raise RuntimeError('CAD intersection failed')
        prop=GProp_GProps();BRepGProp.VolumeProperties_s(op.Shape(),prop);volume=max(0.,prop.Mass());maximum=max(maximum,volume)
        if volume>.01:hits.append(dict(parts=[components[i]['id'],components[j]['id']],overlap_mm3=volume))
       cache[key]=dict(maximum_overlap_mm3=maximum,hits=hits)
      return cache[key]['maximum_overlap_mm3']
     result=dict(upper_components=[components[i]['id'] for i in upper],lower_components=[components[j]['id'] for j in lower],excluded_servo_mating_groups=manifest['servo_component_groups'],anchor_cad_mm=anchor.tolist(),axis_cad=[0,0,1],neutral_overlap_mm3=overlap(0.),threshold_mm3=.01,bounds=[])
     assert result['neutral_overlap_mm3']<=.01
     results[leg]=result
     for sign in (-1,1):
      clear=0.;blocked=None
      for step in range(1,21):
       angle=sign*step*.05
       if overlap(angle)>.01:blocked=angle;break
       clear=angle
      if blocked is not None:
       for _ in range(12):
        mid=(clear+blocked)/2
        if overlap(mid)>.01:blocked=mid
        else:clear=mid
      bound=dict(sign=sign,clear_rad=clear,blocked_rad=blocked,clear_overlap_mm3=overlap(clear),blocked_overlap_mm3=overlap(blocked) if blocked is not None else None)
      result['bounds'].append(bound);result['samples']=[dict(angle_rad=k,**v) for k,v in sorted(cache.items())]
      (out/'knee_clearance.json').write_text(json.dumps(dict(model_id=profile['model_id'],step_sha256=manifest['source_sha256'],limitation='Ideal CAD first interference inside nominal +/-1 rad; no manufacturing guard band applied; adjacent upper/lower pairs only',legs=results),indent=2))
      print(leg,bound,flush=True)
if __name__=='__main__':main()

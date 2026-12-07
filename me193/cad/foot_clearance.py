"""Exact STEP BRep foot-to-shank interference scan; coordinates remain CAD mm."""

def main():
    from pathlib import Path
    import json,math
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
    from OCP.BRepTools import BRepTools
    out=Path('artifacts/cad_foot_clearance');out.mkdir(exist_ok=True)
    doc=TDocStd_Document(TCollection_ExtendedString('clearance'));reader=STEPCAFControl_Reader();reader.ReadFile('cad/me193robot.STEP');reader.Transfer(doc);st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main());roots=Seq();st.GetFreeShapes(roots);shapes=[]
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
    a=json.loads(Path('artifacts/cad_inspection/assembly.json').read_text());results={}
    for leg,idx in [('fl',41),('rl',51),('rr',61),('fr',71)]:
     foot=shapes[idx];shank=shapes[idx-1];c=a['components'][idx];bore=next(v for v in c['cylinders'] if abs(v['radius_mm']-4)<1e-5);p=bore['origin_mm'];axis=gp_Ax1(gp_Pnt(*p),gp_Dir(0,0,1));cache={}
     BRepTools.Write_s(foot,str(out/(leg+'_foot.brep')));BRepTools.Write_s(shank,str(out/(leg+'_shank.brep')))
     def overlap(deg):
      key=round(deg,8)
      if key not in cache:
       t=gp_Trsf();t.SetRotation(axis,math.radians(deg));moved=foot.Moved(TopLoc_Location(t));op=BRepAlgoAPI_Common(moved,shank);op.Build()
       if not op.IsDone():raise RuntimeError('BRep intersection failed')
       prop=GProp_GProps();BRepGProp.VolumeProperties_s(op.Shape(),prop);cache[key]=max(0.,prop.Mass())
      return cache[key]
     coarse=[dict(angle_deg=deg,overlap_mm3=overlap(deg)) for deg in range(-180,181,10)]
     bounds=[]
     for sign in (-1,1):
      clear=0.;blocked=None
      for step in range(1,37):
       ang=sign*step*5
       if overlap(ang)>.01:blocked=ang;break
       clear=ang
      if blocked is not None:
       for _ in range(14):
        mid=(clear+blocked)/2
        if overlap(mid)>.01:blocked=mid
        else:clear=mid
      bounds.append(dict(clear_deg=clear,blocked_deg=blocked))
     result=dict(foot_component=c['id'],shank_component=a['components'][idx-1]['id'],bore_origin_cad_mm=p,axis_cad=[0,0,1],neutral_overlap_mm3=overlap(0),threshold_mm3=.01,bounds=bounds,coarse=coarse,samples=[dict(angle_deg=k,overlap_mm3=v)for k,v in sorted(cache.items())]);results[leg]=result
     (out/'clearance_scan.json').write_text(json.dumps(results,indent=2),encoding='utf8');print(leg,bounds,'neutral',overlap(0),flush=True)

if __name__=='__main__':main()

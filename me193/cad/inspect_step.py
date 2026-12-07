"""Inspect XCAF occurrences without losing assembly placements or double-counting definitions."""
from pathlib import Path
import json
import numpy as np

def inspect(path='cad/me193robot.STEP',out='artifacts/cad_inspection'):
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TDocStd import TDocStd_Document
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.TDF import TDF_Label
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
    from OCP.TDataStd import TDataStd_Name
    from OCP.TopLoc import TopLoc_Location
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_Box
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRep import BRep_Tool
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_FACE,TopAbs_REVERSED
    from OCP.TopoDS import TopoDS
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    import trimesh
    out=Path(out);out.mkdir(parents=True,exist_ok=True);(out/'meshes').mkdir(exist_ok=True)
    doc=TDocStd_Document(TCollection_ExtendedString('ME193'))
    reader=STEPCAFControl_Reader();reader.SetNameMode(True);reader.SetColorMode(True)
    status=reader.ReadFile(str(path)); print('Read',status,flush=True)
    if not reader.Transfer(doc):raise RuntimeError('STEP transfer failed')
    st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main());roots=TDF_LabelSequence();st.GetFreeShapes(roots)
    def name(label):
        value=TDataStd_Name()
        return value.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(),value) else 'unnamed'
    def matrix(location):
        tr=location.Transformation();return [[tr.Value(i,j) for j in range(1,5)] for i in range(1,4)]+[[0,0,0,1]]
    records=[];shapes={};hierarchy=[]
    def walk(label,parentloc,pathnames):
        n=name(label);loc=parentloc.Multiplied(st.GetLocation_s(label));ref=TDF_Label()
        definition=label
        if st.IsReference_s(label):st.GetReferredShape_s(label,ref);definition=ref
        dn=name(definition);names=pathnames+[n]
        hierarchy.append(dict(path='/'.join(names),definition=dn,assembly=bool(st.IsAssembly_s(definition)),matrix_mm=matrix(loc)))
        if st.IsAssembly_s(definition):
            seq=TDF_LabelSequence();st.GetComponents_s(definition,seq)
            for i in range(1,seq.Length()+1):walk(seq.Value(i),loc,names)
            return
        shape=st.GetShape_s(definition)
        if shape.IsNull():return
        world=shape.Moved(loc);box=Bnd_Box();BRepBndLib.Add_s(world,box)
        props=GProp_GProps();BRepGProp.VolumeProperties_s(world,props)
        center=props.CentreOfMass();inertia=props.MatrixOfInertia();ident=f'part_{len(records):03d}'
        surfprops=GProp_GProps();BRepGProp.SurfaceProperties_s(world,surfprops)
        rec=dict(id=ident,name=dn,occurrence=n,path='/'.join(names),matrix_mm=matrix(loc),surface_mm2=surfprops.Mass(),
                 bbox_mm=[box.CornerMin().X(),box.CornerMin().Y(),box.CornerMin().Z(),box.CornerMax().X(),box.CornerMax().Y(),box.CornerMax().Z()],volume_mm3=props.Mass(),com_mm=[center.X(),center.Y(),center.Z()],
                 unit_density_inertia_mm5=[[inertia.Value(i,j) for j in range(1,4)] for i in range(1,4)])
        records.append(rec);shapes[ident]=world
        BRepMesh_IncrementalMesh(world,.8,False,.4,True).Perform()
        vertices=[];faces=[];cylinders=[];ex=TopExp_Explorer(world,TopAbs_FACE)
        while ex.More():
            face=TopoDS.Face(ex.Current());floc=TopLoc_Location();tri=BRep_Tool.Triangulation_s(face,floc)
            surface=BRepAdaptor_Surface(face)
            if surface.GetType()==GeomAbs_Cylinder:
                cylinder=surface.Cylinder();axis=cylinder.Axis();p=axis.Location();v=axis.Direction()
                cylinders.append(dict(radius_mm=cylinder.Radius(),origin_mm=[p.X(),p.Y(),p.Z()],axis=[v.X(),v.Y(),v.Z()]))
            if tri is not None:
                start=len(vertices);transform=floc.Transformation()
                for i in range(1,tri.NbNodes()+1):
                    p=tri.Node(i).Transformed(transform);vertices.append([p.X()*.001,p.Y()*.001,p.Z()*.001])
                for i in range(1,tri.NbTriangles()+1):
                    a,b,c=tri.Triangle(i).Get();faces.append([start+a-1,start+c-1,start+b-1] if face.Orientation()==TopAbs_REVERSED else [start+a-1,start+b-1,start+c-1])
            ex.Next()
        if vertices:
            mesh=trimesh.Trimesh(vertices=vertices,faces=faces,process=True);mesh.export(out/'meshes'/f'{ident}.stl');rec['mesh']=f'meshes/{ident}.stl';rec['triangles']=len(mesh.faces)
        rec['cylinders']=cylinders
        print(ident,dn,rec['com_mm'],flush=True)
    for i in range(1,roots.Length()+1):walk(roots.Value(i),TopLoc_Location(),[])
    (out/'assembly.json').write_text(json.dumps(dict(source=str(path),units='mm in metadata; meshes meters',components=records,hierarchy=hierarchy),indent=2))
    return records

if __name__=='__main__':inspect()

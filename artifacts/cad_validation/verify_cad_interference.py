"""Independent BRep reload/transform check of recorded CAD interference bounds."""
import json,math
from pathlib import Path
from OCP.TopoDS import TopoDS_Shape
from OCP.BRep import BRep_Builder
from OCP.BRepTools import BRepTools
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf,gp_Ax1,gp_Pnt,gp_Dir
ROOT=Path(__file__).resolve().parents[2]

def volume(shape):
    props=GProp_GProps();BRepGProp.VolumeProperties_s(shape,props);return props.Mass()

def main():
    folder=ROOT/'artifacts/cad_foot_clearance';scan=json.loads((folder/'clearance_scan.json').read_text())
    manifest=json.loads((ROOT/'models/cad_passive/manifest.json').read_text());components={c['id']:c for c in manifest['components']}
    report={}
    for leg,entry in scan.items():
        foot=TopoDS_Shape();shank=TopoDS_Shape()
        assert BRepTools.Read_s(foot,str(folder/(leg+'_foot.brep')),BRep_Builder())
        assert BRepTools.Read_s(shank,str(folder/(leg+'_shank.brep')),BRep_Builder())
        for shape,key in ((foot,'foot_component'),(shank,'shank_component')):
            assert abs(volume(shape)-components[entry[key]]['volume_mm3'])<1e-3
        samples=[]
        for bound in entry['bounds']:
            direction=1 if bound['clear_deg']>0 else -1
            for expected,angle in (('clear',bound['clear_deg']-direction*.1),('blocked',bound['blocked_deg']+direction*.1)):
                transform=gp_Trsf();transform.SetRotation(gp_Ax1(gp_Pnt(*entry['bore_origin_cad_mm']),gp_Dir(*entry['axis_cad'])),math.radians(angle))
                # Separate transformation implementation from the production scan.
                moved=BRepBuilderAPI_Transform(foot,transform,True).Shape()
                overlap=BRepAlgoAPI_Common(moved,shank);overlap.Build();assert overlap.IsDone()
                measured=max(0,volume(overlap.Shape()));samples.append(dict(angle_deg=angle,expected=expected,overlap_mm3=measured))
                assert (measured>entry['threshold_mm3'])==(expected=='blocked')
        report[leg]=dict(component_volumes_verified=True,samples=samples)
        print(leg,'verified',flush=True)
    (ROOT/'artifacts/cad_validation/cad_interference_verification.json').write_text(json.dumps(report,indent=2))
if __name__=='__main__':main()

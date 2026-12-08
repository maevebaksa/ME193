"""Exact point check of the published crawl's RR knee against original CAD solids."""
from pathlib import Path
import json
import numpy as np
from OCP.BRepTools import BRepTools
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Shape
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf,gp_Ax1,gp_Pnt,gp_Dir
from OCP.TopLoc import TopLoc_Location

folder=Path('artifacts/cad_validation/knee_clearance')
manifest=json.loads(Path('models/cad_bracket/manifest.json').read_text())
gait=json.loads(Path('gaits/cad-bracket/four-leg-fast.json').read_text())
angle=gait['trajectory']['frames'][0]['positions']['rr_knee']
anchor=np.array(manifest['cad_to_robot_rotation']).T@np.array(manifest['links']['rr_lower']['origin_robot_m'])*1000
shapes={}
for name in ('part_052','part_057','part_060'):
    shape=TopoDS_Shape();assert BRepTools.Read_s(shape,str(folder/(name+'.brep')),BRep_Builder());shapes[name]=shape
rotation=gp_Trsf();rotation.SetRotation(gp_Ax1(gp_Pnt(*anchor),gp_Dir(0,0,1)),angle)
hits=[]
for name in ('part_057','part_060'):
    lower=shapes[name].Moved(TopLoc_Location(rotation))
    operation=BRepAlgoAPI_Common(shapes['part_052'],lower);operation.Build();assert operation.IsDone()
    prop=GProp_GProps();BRepGProp.VolumeProperties_s(operation.Shape(),prop)
    hits.append(dict(parts=['part_052',name],overlap_mm3=prop.Mass()))
result=dict(gait_id=gait['id'],phase=0,rr_knee_rad=angle,axis_cad=[0,0,1],anchor_cad_mm=anchor.tolist(),pairs=hits)
(folder/'published_crawl_phase0.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

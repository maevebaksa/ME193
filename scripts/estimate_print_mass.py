"""Orientation-aware layer shell/core mass properties; never edits canonical models."""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS'):os.environ[key]='1'
import argparse,hashlib,json,math,time
from pathlib import Path
import numpy as np
import trimesh
from shapely import MultiLineString,build_area

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'artifacts/mass_audit_2026_12_08'
RHO=1240.;WALL=.0016;SKIN=.001;INFILL=.4


def moments(shape):
    """Area, first moments, and second raw moments of polygons including holes."""
    total=np.zeros(6)
    if shape.is_empty:return total
    polygons=[shape] if shape.geom_type=='Polygon' else list(shape.geoms)
    for polygon in polygons:
        if polygon.geom_type!='Polygon':continue
        for sign,ring in [(1,polygon.exterior),*[(-1,r) for r in polygon.interiors]]:
            p=np.asarray(ring.coords);x,y=p[:-1].T;X,Y=p[1:].T;c=x*Y-X*y
            values=np.array([c.sum()/2,((x+X)*c).sum()/6,((y+Y)*c).sum()/6,
                ((x*x+x*X+X*X)*c).sum()/12,((y*y+y*Y+Y*Y)*c).sum()/12,
                ((2*x*y+x*Y+X*y+2*X*Y)*c).sum()/24])
            total+=sign*np.sign(values[0])*values
    return total


def integrate(mesh,axis,step):
    order=[i for i in range(3) if i!=axis]+[axis]
    shifted=mesh.copy();origin=shifted.center_mass.copy();shifted.vertices=(shifted.vertices-origin)[:,order]
    lo,hi=shifted.bounds[:,2];count=max(1,math.ceil((hi-lo)/step));h=(hi-lo)/count
    heights=lo+(np.arange(count)+.5)*h;sections=[]
    for z in heights:
        segments=trimesh.intersections.mesh_plane(shifted,[0,0,1],[0,0,z])
        sections.append(build_area(MultiLineString(np.round(segments[:,:,:2],10).tolist())) if len(segments) else build_area(MultiLineString([])))
    # Nearest layer count approximates1mm; half-step checks expose discretization.
    neighbors=max(1,round(SKIN/h));mass=0.;first=np.zeros(3);second=np.zeros((3,3));solid_volume=0.;core_volume=0.
    for i,(z,polygon) in enumerate(zip(heights,sections)):
        whole=moments(polygon);solid_volume+=whole[0]*h
        core=polygon.buffer(-WALL,join_style='mitre')
        if i<neighbors or i+neighbors>=count:core=core.difference(core)
        else:
            for j in range(i-neighbors,i+neighbors+1):
                if j!=i:core=core.intersection(sections[j])
                if core.is_empty:break
        inner=moments(core);core_volume+=inner[0]*h
        a,mx,my,xx,yy,xy=(whole-(1-INFILL)*inner)*RHO*h
        mass+=a;first+=np.array([mx,my,z*a]);second+=np.array([[xx,xy,z*mx],[xy,yy,z*my],[z*mx,z*my,(z*z+h*h/12)*a]])
    if mass<=0:raise ValueError('No integrated material')
    center=first/mass;I=np.trace(second)*np.eye(3)-second-mass*(np.dot(center,center)*np.eye(3)-np.outer(center,center))
    inverse=np.argsort(order);center=center[inverse]+origin;I=I[np.ix_(inverse,inverse)]
    assert np.linalg.eigvalsh(I).min()>0
    return dict(mass_kg=float(mass),com_cad_m=center.tolist(),inertia_com_cad_kg_m2=I.tolist(),solid_volume_m3=float(solid_volume),core_volume_m3=float(core_volume),layers=count,actual_integration_step_m=float(h),skin_neighbor_layers=neighbors,build_axis_cad='xyz'[axis])


def self_test():
    from shapely.geometry import box
    a=moments(box(-2,-3,2,3));np.testing.assert_allclose(a,[24,0,0,32,72,0])
    cavity=box(-2,-3,2,3).difference(box(-1,-1,1,1));assert abs(moments(cavity)[0]-20)<1e-12
    mesh=trimesh.creation.box(extents=[.02,.03,.01]);r=integrate(mesh,2,.001)
    core=(.02-2*WALL)*(.03-2*WALL)*(.01-2*SKIN)
    expected=RHO*(.02*.03*.01-(1-INFILL)*core)
    assert abs(r['mass_kg']-expected)<1e-12,(r['mass_kg'],expected)
    np.testing.assert_allclose(r['com_cad_m'],0,atol=1e-14)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--step-mm',type=float,default=.5);parser.add_argument('--convergence',action='store_true')
    parser.add_argument('--out',default=str(OUT.relative_to(ROOT)));args=parser.parse_args()
    output=ROOT/args.out
    if not math.isfinite(args.step_mm) or args.step_mm<=0:raise ValueError('Integration step must be positive and finite')
    if output.exists() and any(output.iterdir()):raise ValueError('Preserve existing mass evidence; choose a fresh --out directory')
    self_test();output.mkdir(parents=True,exist_ok=True);source=ROOT/'artifacts/cad_inspection/assembly.json';manifest=ROOT/'models/cad_clearance/manifest.json'
    original=json.loads(source.read_text());current=json.loads(manifest.read_text());records=[];cache={};started=time.time()
    for component in current['components']:
        if component.get('mass_category')!='pla':continue
        raw=next(c for c in original['components'] if c['id']==component['id'])
        mesh=trimesh.load(source.parent/raw['mesh'],process=True);mesh.process(validate=True)
        if not mesh.is_watertight:raise ValueError('Nonwatertight print geometry: '+component['id'])
        center=mesh.center_mass.copy();normalized=mesh.copy();normalized.vertices-=center
        vertices=np.round(np.unique(np.round(normalized.vertices,9),axis=0),8);key=hashlib.sha256(vertices.tobytes()).hexdigest()
        orientations=[]
        for axis in range(3):
            lookup=(key,axis,args.step_mm)
            if lookup not in cache:cache[lookup]=integrate(normalized,axis,args.step_mm*.001)
            result=json.loads(json.dumps(cache[lookup]));result['com_cad_m']=(np.array(result['com_cad_m'])+center).tolist();orientations.append(result)
        default_axis=int(np.argmin(mesh.extents));selected=json.loads(json.dumps(orientations[default_axis]))
        unanchored=selected['mass_kg']
        if component['id']=='part_072':
            factor=.350/unanchored;selected['mass_kg']=.350;selected['inertia_com_cad_kg_m2']=(np.array(selected['inertia_com_cad_kg_m2'])*factor).tolist()
            selected['mass_basis']='User approximate350g canopy anchor; uniformly rescaled integrated material distribution; engineering sensitivity300–500g, not measured confidence'
        row=dict(id=component['id'],name=component['name'],old_mass_kg=component['mass_kg'],cad_volume_m3=component['volume_mm3']*1e-9,mesh_sha256=hashlib.sha256((source.parent/raw['mesh']).read_bytes()).hexdigest(),orientations=orientations,selected=selected,unanchored_default_mass_kg=unanchored,default_basis='Smallest CAD-axis bounding-box extent aligned with buildZ; assumed flat placement, not known print orientation')
        rotation=np.array(current['cad_to_robot_rotation'])
        row.update(mass_kg=selected['mass_kg'],com_robot_m=(rotation@np.array(selected['com_cad_m'])).tolist(),inertia_com_kg_m2=(rotation@np.array(selected['inertia_com_cad_kg_m2'])@rotation.T).tolist(),frame='Global robot CAD-zero frame; COM m, inertia about own COM in global robot axes kg m2')
        if args.convergence and component['id'] in ('part_000','part_072','part_081'):
            fine=integrate(mesh,default_axis,args.step_mm*.0005);row['half_step_check']=fine;row['relative_mass_change_half_step']=(fine['mass_kg']-unanchored)/unanchored
        records.append(row)
        result=dict(method='Layer polygon erosion/intersection:1.6mm walls,1mm skins,40%uniform core; holes preserved; slice integration not actual slicer toolpath',density_kg_m3=RHO,integration_step_mm=args.step_mm,canopy_anchor_kg=.350,canopy_engineering_range_kg=[.300,.500],components=records,source_hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (source,manifest,Path(__file__))},elapsed_s=time.time()-started)
        (output/'printed_mass_estimate.json').write_text(json.dumps(result,indent=2)+'\n')
        print(component['id'],component['name'],'old',round(component['mass_kg']*1000,1),'new',round(selected['mass_kg']*1000,1),'axis',selected['build_axis_cad'],flush=True)
    result['complete']=len(records)==22;result['printed_mass_kg']=sum(r['selected']['mass_kg'] for r in records)
    result['non_pla_mass_kg']=sum(c['mass_kg'] for c in current['components'] if c.get('mass_category')!='pla')
    result['estimated_robot_mass_kg']=result['printed_mass_kg']+result['non_pla_mass_kg']
    (output/'printed_mass_estimate.json').write_text(json.dumps(result,indent=2)+'\n');print('DONE',result['estimated_robot_mass_kg'],flush=True)


if __name__=='__main__':main()

"""Offline parametric CAD-foot scaling and fixed, passive hinge-stop hypotheses.

This mutates an in-memory MJCF tree only. It never edits CAD, installed models,
servo configuration or hardware. Scaling is a design sensitivity, not printable
CAD: it scales the pin bore too, and new mechanical clearances are unverified.
"""
import copy
import math
import re
import numpy as np

LEGS=('fl','fr','rl','rr')
PRESETS={
    'baseline':dict(id='baseline'),
    'shorter':dict(id='shorter',scale=[.8,1.,1.]),
    'longer':dict(id='longer',scale=[1.2,1.,1.]),
    'wider':dict(id='wider',scale=[1.,1.3,1.]),
    'short_wide':dict(id='short_wide',scale=[.8,1.3,1.]),
    'shorter_constant_mass':dict(id='shorter_constant_mass',scale=[.8,1.,1.],mass_mode='constant_mass'),
    'wider_constant_mass':dict(id='wider_constant_mass',scale=[1.,1.3,1.],mass_mode='constant_mass'),
    'stop_15':dict(id='stop_15',hinge_offsets_deg=[-15.,15.]),
    'stop_25':dict(id='stop_25',hinge_offsets_deg=[-25.,25.]),
    'stop_35':dict(id='stop_35',hinge_offsets_deg=[-35.,35.]),
    'stop_asymmetric':dict(id='stop_asymmetric',hinge_offsets_deg=[-15.,35.]),
    'short_wide_stop25':dict(id='short_wide_stop25',scale=[.8,1.3,1.],hinge_offsets_deg=[-25.,25.]),
}
VARIANTS=PRESETS


def validate_variant(variant):
    if not isinstance(variant,dict) or set(variant)-{'id','scale','mass_mode','hinge_offsets_deg'}:
        raise ValueError('Unknown foot variant fields')
    v=copy.deepcopy(variant)
    v.setdefault('id','baseline')
    if not isinstance(v.get('id'),str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,60}',v['id']):
        raise ValueError('Invalid variant id')
    v.setdefault('scale',[1.,1.,1.]);v.setdefault('mass_mode','constant_density')
    if not isinstance(v['scale'],(list,tuple)) or len(v['scale'])!=3 or any(type(x) not in (int,float) or not math.isfinite(x) or not .5<=x<=2. for x in v['scale']):
        raise ValueError('Scale must be three finite values in 0.5..2')
    if v['mass_mode'] not in ('constant_density','constant_mass'):
        raise ValueError('Unknown foot mass hypothesis')
    offsets=v.get('hinge_offsets_deg')
    if offsets is not None:
        if not isinstance(offsets,(list,tuple)) or len(offsets)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) or abs(x)>180 for x in offsets) or not offsets[0]<offsets[1]:
            raise ValueError('Hinge offsets require finite lower < upper in -180..180 degrees')
    return v


def _numbers(value):return np.asarray([float(x) for x in value.split()],dtype=float)
def _fmt(values):return ' '.join(format(float(x),'.16g') for x in values)


def transformed_inertia(inertia,scale,mass_ratio):
    """Transform a CM inertia tensor under affine geometric scaling."""
    inertia=np.asarray(inertia,dtype=float);s=np.diag(scale)
    second=np.eye(3)*np.trace(inertia)/2-inertia
    transformed=mass_ratio*s@second@s
    result=np.eye(3)*np.trace(transformed)-transformed
    if np.linalg.eigvalsh(result).min()<=0:raise ValueError('Foot inertia became nonpositive')
    return result


def apply_variant(tree,profile,variant,reference_hardware_pose):
    """Modify foot meshes/inertials/stops, with fixed stop centers from reference.

    ``tree`` is an Element, with asset paths already resolved by the caller.
    Offsets use signed CAD +Y pin angles, NOT world tilt or an automatically
    changing ankle reference. They intersect the original stop interval.
    Reference pose should be fixed across the study, not recomputed per frame.
    """
    from scripts.foot_catch_sim import to_cad,wrap
    v=validate_variant(variant);scale=np.asarray(v['scale'],dtype=float)
    shape_changed=not np.array_equal(scale,np.ones(3))
    limits_changed=v.get('hinge_offsets_deg') is not None
    result=dict(variant=v,feet={},scope='Scaled CAD sensitivity only, not manufacturing CAD or clearance validation. Stops are fixed passive relative-joint limits, not world-leveling control.')
    if not shape_changed and not limits_changed:
        result['identity']=True
        return result
    cad=to_cad(profile,reference_hardware_pose)
    asset=tree.find('asset')
    if asset is None:raise ValueError('Missing asset section')
    # Work on a copy so malformed variants never partly mutate the caller tree.
    working=copy.deepcopy(tree);assets=working.find('asset')
    for leg in LEGS:
        body=working.find(f'.//body[@name="{leg}_pad"]')
        if body is None:raise ValueError('Missing foot body '+leg)
        joint=body.find(f'joint[@name="{leg}_foot_pin"]');inertial=body.find('inertial')
        if joint is None or inertial is None:raise ValueError('Missing passive joint or inertial')
        before_mass=float(inertial.get('mass'));before_range=_numbers(joint.get('range'))
        entry=dict(mass_before_kg=before_mass,mass_after_kg=before_mass,hinge_before_rad=before_range.tolist(),hinge_after_rad=before_range.tolist())
        if shape_changed:
            ratio=float(np.prod(scale)) if v['mass_mode']=='constant_density' else 1.
            if inertial.get('quat') or inertial.get('diaginertia'):raise ValueError('Requires unrotated full inertia tensor')
            vals=_numbers(inertial.get('fullinertia'))
            tensor=np.array([[vals[0],vals[3],vals[4]],[vals[3],vals[1],vals[5]],[vals[4],vals[5],vals[2]]])
            changed=transformed_inertia(tensor,scale,ratio)
            inertial.set('fullinertia',_fmt([changed[0,0],changed[1,1],changed[2,2],changed[0,1],changed[0,2],changed[1,2]]))
            inertial.set('mass',str(before_mass*ratio));inertial.set('pos',_fmt(_numbers(inertial.get('pos'))*scale))
            entry['mass_after_kg']=before_mass*ratio
            mesh_map={}
            for geom in body.findall('geom'):
                original=geom.get('mesh')
                if original is None:raise ValueError('Foot geometry must be mesh based')
                if geom.get('quat') or geom.get('euler'):raise ValueError('Rotated foot mesh unsupported')
                if original not in mesh_map:
                    mesh=assets.find(f'mesh[@name="{original}"]')
                    if mesh is None:raise ValueError('Missing mesh '+original)
                    duplicate=copy.deepcopy(mesh);name=f'{original}_{leg}_{v["id"]}'
                    if assets.find(f'mesh[@name="{name}"]') is not None:raise ValueError('Variant already applied')
                    duplicate.set('name',name);duplicate.set('scale',_fmt(_numbers(mesh.get('scale','1 1 1'))*scale));assets.append(duplicate);mesh_map[original]=name
                geom.set('mesh',mesh_map[original])
                if geom.get('pos'):geom.set('pos',_fmt(_numbers(geom.get('pos'))*scale))
            centroid=body.find(f'site[@name="{leg}_foot_centroid"]')
            if centroid is not None:centroid.set('pos',inertial.get('pos'))
        if limits_changed:
            center=wrap(-cad[leg+'_hip']-cad[leg+'_knee'])
            requested=np.array(v['hinge_offsets_deg'])*math.pi/180+center
            low=max(before_range[0],requested[0]);high=min(before_range[1],requested[1])
            if not low<high:raise ValueError('Requested stop interval does not overlap CAD interval: '+leg)
            joint.set('range',_fmt([low,high]));joint.set('limited','true')
            entry.update(hinge_reference_rad=center,hinge_requested_rad=requested.tolist(),hinge_after_rad=[low,high])
        result['feet'][leg]=entry
    tree.clear();tree.tag=working.tag;tree.attrib.update(working.attrib);tree.text=working.text;tree.tail=working.tail;tree.extend(list(working))
    result['identity']=False
    return result

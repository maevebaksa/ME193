"""Build a separately versioned mass model without changing CAD geometry or joint limits."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def write(path,value):path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8')
def vec(value):return ' '.join(f'{float(v):.15g}' for v in value)

def aggregate(components,origin):
    mass=sum(c['mass_kg'] for c in components)
    com=sum(c['mass_kg']*np.asarray(c['com_robot_m']) for c in components)/mass
    inertia=np.zeros((3,3))
    for c in components:
        delta=np.asarray(c['com_robot_m'])-com
        inertia+=np.asarray(c['inertia_com_kg_m2'])+c['mass_kg']*(np.dot(delta,delta)*np.eye(3)-np.outer(delta,delta))
    eigen=np.linalg.eigvalsh(inertia)
    if mass<=0 or eigen[0]<=0 or eigen[0]+eigen[1]<eigen[2]-1e-10:raise ValueError('Nonphysical aggregated inertia')
    return mass,com-np.asarray(origin),inertia

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--estimates',default='artifacts/mass_audit_2026_12_08/printed_mass_estimate.json')
    p.add_argument('--out',default='models/cad_mass_v5');args=p.parse_args()
    source=ROOT/'models/cad_clearance';out=(ROOT/args.out).resolve()
    if not out.is_relative_to(ROOT) or out==source:raise ValueError('Choose a new repository output directory')
    if out.exists() and any(out.iterdir()):raise ValueError('Preserve existing model; choose a fresh output')
    estimates_path=ROOT/args.estimates;estimates=json.loads(estimates_path.read_text())
    if not estimates['complete'] or estimates['density_kg_m3']!=1240.:raise ValueError('Finish the confirmed-density print estimate')
    manifest=copy.deepcopy(json.loads((source/'manifest.json').read_text()))
    profile=copy.deepcopy(json.loads((source/'profile.json').read_text()))
    updates={c['id']:c for c in estimates['components']}
    expected={c['id'] for c in manifest['components'] if c.get('mass_category')=='pla'}
    if updates.keys()!=expected:raise ValueError('All PLA parts must be integrated exactly once')
    for component in manifest['components']:
        if component['id'] not in updates:continue
        update=updates[component['id']]
        component['mass_previous_v4_kg']=component['mass_kg']
        for key in ('mass_kg','com_robot_m','inertia_com_kg_m2'):component[key]=update[key]
        component['mass_basis']='Orientation-aware layer shell/core integration; canopy mass anchored to user approximate350g' if component['id']=='part_072' else 'Orientation-aware layer shell/core integration; assumed flat orientation'
        component['print_estimate']=update
    by_id={c['id']:c for c in manifest['components']}
    xml=ET.parse(source/'robot.xml');urdf=ET.parse(source/'robot.urdf')
    new_id='me193-cad-mass-v5';xml.getroot().set('model',new_id);urdf.getroot().set('name',new_id)
    for name,link in manifest['links'].items():
        mass,com,I=aggregate([by_id[n] for n in link['components']],link['origin_robot_m'])
        link.update(mass_kg=mass,com_local_m=com.tolist(),inertia_com_kg_m2=I.tolist())
        inertial=xml.find(f".//body[@name='{name}']/inertial")
        if inertial is None:raise ValueError('Missing explicit inertia '+name)
        inertial.attrib.clear();inertial.set('mass',str(mass));inertial.set('pos',vec(com))
        inertial.set('fullinertia',vec([I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]]))
        u=urdf.find(f".//link[@name='{name}']/inertial")
        u.find('mass').set('value',str(mass));u.find('origin').set('xyz',vec(com))
        u.find('inertia').attrib.update(dict(zip(('ixx','iyy','izz','ixy','ixz','iyz'),map(str,(I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2])))))
    total=sum(link['mass_kg'] for link in manifest['links'].values())
    if abs(total-estimates['estimated_robot_mass_kg'])>1e-9:raise ValueError('Mass accounting mismatch')
    manifest.update(total_mass_kg=total,model_id=new_id,mass_estimates=args.estimates)
    profile.update(model_id=new_id,total_mass_kg=total,mass_estimates_sha256=sha(estimates_path),
        physical_parameters_estimated=True,unmodeled_hardware_mass_kg=0.,
        unmodeled_hardware_note='Wires, tubing, fasteners, adhesives and added pads are not measured; separate0–150g scenarios, not silently assumed included.')
    profile['assumptions']=[s for s in profile['assumptions'] if not s.startswith(('Uniform effective density','Printed shell volume'))]
    profile['assumptions']+=['PLA1240kg/m3,0.4mm extrusion,4walls,5top/bottom0.2mm layers,40%core; integrated layer shell/core COM and inertia.',
        'Actual print orientations unknown: use minimum-height CAD-axis orientation and retain all three axis estimates.',
        'Canopy approximate350g from user, not exact measurement;300–500g is an engineering sensitivity range including the higher CAD-based estimate.',
        'Known purchased assemblies retain separately sourced masses; no duplicate boards or servo assemblies.']
    out.mkdir(parents=True,exist_ok=True);shutil.copytree(source/'meshes',out/'meshes')
    ET.indent(xml,space='  ');xml.write(out/'robot.xml',encoding='unicode')
    ET.indent(urdf,space='  ');urdf.write(out/'robot.urdf',encoding='unicode')
    write(out/'profile.json',profile);write(out/'manifest.json',manifest)
    sources=['scripts/build_mass_model.py','scripts/estimate_print_mass.py',args.estimates,
        'configs/component_masses.json','models/cad_clearance/robot.xml','models/cad_clearance/profile.json','models/cad_clearance/manifest.json']
    provenance={'model_id':new_id,'mass_kg':total,'changed':'Only explicit inertial mass/COM/tensors and identity metadata; geometry, joints, collision and actuation remainv4.',
        'sources':{s:sha(ROOT/s) for s in sources},'outputs':{name:sha(out/name) for name in ('robot.xml','robot.urdf','profile.json','manifest.json')}}
    for s in sources:
        dest=out/'sources'/s;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/s,dest)
    write(out/'provenance.json',provenance)
    import mujoco
    model=mujoco.MjModel.from_xml_path(str(out/'robot.xml'))
    assert abs(float(model.body_mass.sum())-total)<1e-9
    print(json.dumps({'model_id':new_id,'total_mass_kg':total,'printed_parts':len(updates),'actuators':model.nu}))

if __name__=='__main__':main()

"""Build reproducible sensitivity models; never modify the nominal model or run physics trials."""
import copy
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.build_mass_model import aggregate,vec,write,sha

SOURCE=ROOT/'models/cad_mass_v5'
OUT=ROOT/'artifacts/cad_turn_v2/variants'
CASES={
 'canopy_300g':{'canopy':.3},'canopy_500g':{'canopy':.5},
 'printed_orientation_heavy':{'orientation_heavy':True},
 'added_hardware_150g':{'hardware':.15},
 'combined_heavy':{'orientation_heavy':True,'canopy':.5,'hardware':.15},
 'supply_sag':{'torque_scale':.8,'speed_scale':.85},
 'foot_friction_05':{'friction':.5},'foot_friction_11':{'friction':1.1},
 'contact_condim4':{'condim':4},'contact_condim6':{'condim':6},
 'timestep_001':{'timestep':.001},
 'pin_damping_quarter':{'pin_damping':.00025},
 'pin_damping_fourfold':{'pin_damping':.004},
 'pin_friction_005':{'pin_frictionloss':.005},
 'payload_46g':{'payload':.046},
 'contact_solref_004_dt002':{'contact_solref':[.004,1.],'timestep':.002},
 'contact_solref_004_dt001':{'contact_solref':[.004,1.],'timestep':.001},
}

def main():
 import mujoco
 estimates_path=ROOT/'artifacts/mass_audit_2026_12_08/printed_mass_estimate.json'
 estimates=json.loads(estimates_path.read_text());assert estimates['complete']
 nominal=json.loads((SOURCE/'manifest.json').read_text())
 profile0=json.loads((SOURCE/'profile.json').read_text())
 source_paths=[SOURCE/n for n in ('robot.xml','profile.json','manifest.json')]+[estimates_path,Path(__file__),ROOT/'scripts/build_mass_model.py']
 hashes={str(p.relative_to(ROOT)):sha(p) for p in source_paths}
 OUT.mkdir(parents=True,exist_ok=True)
 for p in source_paths:
  target=OUT/'sources'/p.relative_to(ROOT);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,target)
 results=[]
 for name,options in CASES.items():
  out=OUT/name;out.mkdir(exist_ok=True)
  manifest=copy.deepcopy(nominal);profile=copy.deepcopy(profile0);tree=ET.parse(SOURCE/'robot.xml');xml=tree.getroot()
  model_id='me193-cad-mass-v5-sensitivity-'+name.replace('_','-')
  xml.set('model',model_id);xml.find('compiler').set('meshdir',os.path.relpath(SOURCE/'meshes',out).replace('\\','/'))
  R=np.asarray(nominal['cad_to_robot_rotation']);by_id={c['id']:c for c in manifest['components']}
  if options.get('orientation_heavy'):
   for row in estimates['components']:
    orient=max(row['orientations'],key=lambda x:x['mass_kg']);c=by_id[row['id']]
    mass=.350 if row['id']=='part_072' else orient['mass_kg']
    c.update(mass_kg=mass,com_robot_m=(R@np.asarray(orient['com_cad_m'])).tolist(),
      inertia_com_kg_m2=(R@np.asarray(orient['inertia_com_cad_kg_m2'])@R.T*(mass/orient['mass_kg'])).tolist(),
      sensitivity_print_axis=orient['build_axis_cad'])
  if 'canopy' in options:
   c=by_id['part_072'];factor=options['canopy']/c['mass_kg'];c['mass_kg']=options['canopy'];c['inertia_com_kg_m2']=(np.asarray(c['inertia_com_kg_m2'])*factor).tolist()
  if 'hardware' in options:
   base=manifest['links']['base'];mass=options['hardware'];center=np.asarray(base['origin_robot_m'])+[0,0,.12]
   c={'id':'assumed_added_hardware','mass_kg':mass,'com_robot_m':center.tolist(),'inertia_com_kg_m2':(np.eye(3)*(.4*mass*.03**2)).tolist(),'mass_basis':'Engineering scenario: unmeasured 150g sphere radius30mm at base-local [0,0,0.12]m; no collision geometry'}
   manifest['components'].append(c);by_id[c['id']]=c;base['components'].append(c['id']);profile['unmodeled_hardware_mass_kg']=mass
  if 'payload' in options:
   fingers=[c for c in manifest['components'] if 'tpe' in c.get('mass_category','').lower()]
   assert len(fingers)==3
   owners={c['owner_link'] for c in fingers};assert len(owners)==1
   owner=owners.pop();center=np.mean([c['com_robot_m'] for c in fingers],axis=0);mass=options['payload']
   c={'id':'assumed_grasped_payload','owner_link':owner,'mass_kg':mass,'com_robot_m':center.tolist(),'inertia_com_kg_m2':(np.eye(3)*(.4*mass*.021**2)).tolist(),'mass_basis':'Assumed 46g grasped object, sphere radius21mm, at arithmetic mean of three TPE finger COMs; not measured golfball mass or original external CAD position'}
   manifest['components'].append(c);by_id[c['id']]=c;manifest['links'][owner]['components'].append(c['id'])
   options=dict(options,payload_owner=owner,payload_com_robot_m=center.tolist(),payload_radius_m=.021)
  for link_name,link in manifest['links'].items():
   mass,com,I=aggregate([by_id[n] for n in link['components']],link['origin_robot_m'])
   link.update(mass_kg=mass,com_local_m=com.tolist(),inertia_com_kg_m2=I.tolist())
   inertial=xml.find(f".//body[@name='{link_name}']/inertial");inertial.attrib.clear()
   inertial.attrib.update(mass=str(mass),pos=vec(com),fullinertia=vec([I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]]))
  if 'torque_scale' in options:
   profile['actuator']['torque_limit_nm']*=options['torque_scale'];profile['actuator']['speed_limit_rad_s']*=options['speed_scale']
   for actuator in xml.findall('actuator/position'):
    torque=profile['actuator']['torque_limit_nm'];actuator.set('forcerange',vec([-torque,torque]))
  for leg in ('fl','fr','rl','rr'):
   geom=xml.find(f".//geom[@name='{leg}_foot']")
   if 'friction' in options:geom.set('friction',vec([options['friction'],.005,.0001]))
   if 'condim' in options:geom.set('condim',str(options['condim']));geom.set('friction','.8 .002 .0001')
   if 'contact_solref' in options:geom.set('solref',vec(options['contact_solref']))
   joint=xml.find(f".//joint[@name='{leg}_foot_pin']")
   for key,attribute in (('pin_damping','damping'),('pin_frictionloss','frictionloss')):
    if key in options:joint.set(attribute,str(options[key]))
  if 'timestep' in options:xml.find('option').set('timestep',str(options['timestep']))
  if 'contact_solref' in options:
   # Apply consistently to floor/body contacts as well as priority-1 feet.
   xml.find('default/geom').set('solref',vec(options['contact_solref']))
   for geom in xml.findall('.//worldbody//geom'):geom.set('solref',vec(options['contact_solref']))
  total=sum(c['mass_kg'] for c in manifest['components'])
  changes={'scenario':name,'parameters':options,'engineering_assumption_not_measurement':True,'geometry_and_joint_limits_unchanged':True}
  manifest.update(model_id=model_id,total_mass_kg=total,sensitivity=changes)
  profile.update(model_id=model_id,total_mass_kg=total,sensitivity=changes)
  profile['contact_scenario']='sensitivity_'+name if ('friction' in options or 'condim' in options) else profile['contact_scenario']
  # Keep descriptive passive metadata synchronized with the actual XML.
  for value in profile.values():
   if isinstance(value,dict):
    for entry in value.values():
     if isinstance(entry,dict) and 'damping_Nm_s_rad' in entry:
      if 'pin_damping' in options:entry['damping_Nm_s_rad']=options['pin_damping']
      if 'pin_frictionloss' in options:entry['frictionloss_Nm']=options['pin_frictionloss']
  ET.indent(tree,space='  ');tree.write(out/'robot.xml',encoding='unicode');write(out/'profile.json',profile);write(out/'manifest.json',manifest)
  model=mujoco.MjModel.from_xml_path(str(out/'robot.xml'))
  assert abs(model.body_mass.sum()-total)<1e-9 and model.nu==10
  for link_name,link in manifest['links'].items():
   bid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,link_name);rotation=np.zeros(9);mujoco.mju_quat2Mat(rotation,model.body_iquat[bid]);rotation=rotation.reshape(3,3)
   np.testing.assert_allclose(rotation@np.diag(model.body_inertia[bid])@rotation.T,link['inertia_com_kg_m2'],rtol=1e-8,atol=1e-12)
  outputs={n:sha(out/n) for n in ('robot.xml','profile.json','manifest.json')}
  write(out/'provenance.json',{'sources':hashes,'outputs':outputs,'scenario':changes,'compiled_mass_kg':float(model.body_mass.sum()),'compile_and_tensor_check_passed':True})
  results.append({'name':name,'model_id':model_id,'mass_kg':total,'profile':str((out/'profile.json').relative_to(ROOT)),'parameters':options,'outputs':outputs})
 assert hashes=={str(p.relative_to(ROOT)):sha(p) for p in source_paths}
 write(OUT/'summary.json',{'complete':True,'canonical_model_unchanged':True,'cases':results,'source_hashes':hashes})
 print(json.dumps({'complete':True,'cases':len(results),'names':list(CASES)}))

if __name__=='__main__':main()

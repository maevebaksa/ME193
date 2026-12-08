"""Add isolated, unmeasured servo PD sensitivity cases without changing existing variants."""
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.build_mass_model import sha,write

def main():
 import mujoco
 source=ROOT/'models/cad_mass_v5';out=ROOT/'artifacts/cad_turn_v2/pd_variants'
 protected=[p for base in (source,ROOT/'artifacts/cad_turn_v2/variants') for p in base.rglob('*') if p.is_file()]
 before={p:sha(p) for p in protected}
 out.mkdir(parents=True,exist_ok=True)
 sources=[source/n for n in ('robot.xml','profile.json','manifest.json')]+[Path(__file__)]
 hashes={p.relative_to(ROOT).as_posix():sha(p) for p in sources}
 for p in sources:
  dest=out/'sources'/p.relative_to(ROOT);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest)
 nominal=mujoco.MjModel.from_xml_path(str(source/'robot.xml'));rows=[]
 for name,kp,kv,scale in [('servo_pd_half',9.,.35,.5),('servo_pd_double',36.,1.4,2.)]:
  case=out/name;case.mkdir(exist_ok=True);tree=ET.parse(source/'robot.xml');xml=tree.getroot()
  identity='me193-cad-mass-v5-sensitivity-'+name.replace('_','-');xml.set('model',identity)
  import os
  xml.find('compiler').set('meshdir',os.path.relpath(source/'meshes',case).replace('\\','/'))
  for actuator in xml.findall('actuator/position'):
   assert float(actuator.get('kp'))==18 and float(actuator.get('kv'))==.7
   actuator.set('kp',str(kp));actuator.set('kv',str(kv))
  parameters={'kp':kp,'kv':kv,'gain_scale':scale,'units':{'kp':'N m/rad','kv':'N m s/rad'},'engineering_assumption_not_measurement':True}
  for filename in ('profile.json','manifest.json'):
   data=json.loads((source/filename).read_text());data.update(model_id=identity,sensitivity={'scenario':name,'parameters':parameters,'geometry_and_joint_limits_unchanged':True})
   if filename=='profile.json':data['actuator']['pd_assumption']=parameters
   write(case/filename,data)
  ET.indent(tree,space='  ');tree.write(case/'robot.xml',encoding='unicode')
  m=mujoco.MjModel.from_xml_path(str(case/'robot.xml'))
  for field in ('jnt_range','body_mass','body_inertia','body_ipos','mesh_vert','geom_pos','actuator_forcerange'):
   np.testing.assert_array_equal(getattr(m,field),getattr(nominal,field))
  np.testing.assert_allclose(m.actuator_gainprm[:,0],kp)
  np.testing.assert_allclose(m.actuator_biasprm[:,1],-kp)
  np.testing.assert_allclose(m.actuator_biasprm[:,2],-kv)
  outputs={n:sha(case/n) for n in ('robot.xml','profile.json','manifest.json')}
  write(case/'provenance.json',{'sources':hashes,'outputs':outputs,'parameters':parameters,'compile_checks_passed':True,'changed':'Only servo position/velocity gains and model identity; mass, torque-speed limits and geometry unchanged'})
  rows.append({'name':name,'model_id':identity,'profile':(case/'profile.json').relative_to(ROOT).as_posix(),'mass_kg':float(m.body_mass.sum()),'parameters':parameters,'outputs':outputs})
 assert before=={p:sha(p) for p in protected},'Protected input changed'
 write(out/'summary.json',{'complete':True,'canonical_model_and_existing_17_variants_unchanged':True,'cases':rows,'source_hashes':hashes})
 print(json.dumps({'complete':True,'cases':2,'protected_files_unchanged':len(protected)}))

if __name__=='__main__':main()

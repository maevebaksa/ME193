"""Full CAD URDF snippets and highlighted images for the user's own slides."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET
import numpy as np

def export(out='artifacts/cad_clearance_inspection/slide_assets',model_dir='models/cad_clearance'):
    import mujoco
    import imageio.v2 as imageio
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    m=mujoco.MjModel.from_xml_path(str(Path(model_dir)/'robot.xml'));d=mujoco.MjData(m);mujoco.mj_forward(m,d)
    r=mujoco.Renderer(m,height=800,width=1280);cam=mujoco.MjvCamera();cam.azimuth=135;cam.elevation=-23;cam.distance=1.1;cam.lookat[:]=[.1,0,.21];opt=mujoco.MjvOption();opt.geomgroup[3]=0
    basecolors=m.geom_rgba.copy();index=[]
    try:
        r.update_scene(d,camera=cam,scene_option=opt);imageio.imwrite(out/'complete_robot.png',r.render())
        root=ET.parse(Path(model_dir)/'robot.urdf').getroot()
        for item in root:
            if item.tag not in ('link','joint'):continue
            name=item.get('name');target=name if item.tag=='link' else item.find('child').get('link');bid=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,target)
            m.geom_rgba[:]=basecolors
            for gi in range(m.ngeom):
                if m.geom_bodyid[gi]>0:m.geom_rgba[gi]=[.25,.3,.35,.18]
                if m.geom_bodyid[gi]==bid:m.geom_rgba[gi]=[1,.6,.15,1]
            r.update_scene(d,camera=cam,scene_option=opt)
            if item.tag=='joint':
                jid=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,name)
                mujoco.mjv_initGeom(r.scene.geoms[r.scene.ngeom],mujoco.mjtGeom.mjGEOM_SPHERE,np.array([.009,.009,.009]),d.xanchor[jid],np.eye(3).ravel(),np.array([1.,.1,.15,1.]));r.scene.ngeom+=1
            stem=item.tag+'_'+name;imageio.imwrite(out/(stem+'.png'),r.render());(out/(stem+'.xml')).write_text(ET.tostring(item,encoding='unicode')+'\n')
            index.append(dict(kind=item.tag,name=name,urdf=stem+'.xml',highlight=stem+'.png',note='Red sphere marks joint anchor' if item.tag=='joint' else 'Orange highlights this link'))
    finally:r.close()
    (out/'urdf_index.json').write_text(json.dumps(index,indent=2)+'\n')
    return out

if __name__=='__main__':print(export())

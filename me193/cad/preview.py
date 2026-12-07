from pathlib import Path
import json
import numpy as np
import trimesh
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

R=np.array([[-1,0,0],[0,0,1],[0,1,0]])
def preview():
    root=Path('artifacts/cad_inspection');a=json.loads((root/'assembly.json').read_text());fig=plt.figure(figsize=(15,7));ax=fig.add_subplot(121,projection='3d');side=fig.add_subplot(122)
    allverts=[]
    for c in a['components']:
        if c['name']=='golfball':continue
        mesh=trimesh.load(root/c['mesh']);v=np.asarray(mesh.vertices)@R.T;allverts.extend(v)
        color='#f5a742' if 'pnunet' in c['name'] else ('#39a6b5' if c['name'] in ('legdualservo','legsingleservo','leg_gripper','foot','shell','palte','palte2','servomount') else '#64748b')
        step=max(1,len(mesh.faces)//700);polys=v[mesh.faces[::step]]
        ax.add_collection3d(Poly3DCollection(polys,facecolors=color,edgecolors='none',alpha=.8))
        side.scatter(v[::max(1,len(v)//250),0],v[::max(1,len(v)//250),2],s=1,color=color)
    v=np.array(allverts);lo=v.min(0);hi=v.max(0);ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),zlim=(lo[2],hi[2]),xlabel='Forward +X (m)',ylabel='Left +Y (m)',zlabel='Up +Z (m)');ax.set_box_aspect(hi-lo);ax.view_init(elev=25,azim=-55)
    side.set(xlabel='Forward +X (m)',ylabel='Up +Z (m)',title='CAD side view; raw assembly pose');side.set_aspect('equal');side.grid(alpha=.2)
    fig.suptitle('Actual STEP assembly — front is the gripper direction, CAD −X; up is CAD +Y');fig.tight_layout();fig.savefig(root/'assembly_preview.png',dpi=160)
    print('Bounds meters',lo,hi,'dimensions',hi-lo)
if __name__=='__main__':preview()

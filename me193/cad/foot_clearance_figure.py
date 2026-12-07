"""Draw projected exact CAD mesh shapes at measured passive angular boundaries."""
from pathlib import Path
import json,math,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
out=Path('artifacts/cad_foot_clearance');scan=json.loads((out/'clearance_scan.json').read_text());manifest=json.loads(Path('models/cad_bracket/manifest.json').read_text())
def triangles(path):
 b=Path(path).read_bytes();n=int.from_bytes(b[80:84],'little');d=np.frombuffer(b,offset=84,count=n,dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')]));return d['vertices'].astype(float)
fig,axes=plt.subplots(2,3,figsize=(12,8))
for row,leg in enumerate(('fl','rl')):
 s=scan[leg];pin=np.array(manifest['links'][leg+'_pad']['origin_robot_m']);lower=np.array(manifest['links'][leg+'_lower']['origin_robot_m']);foot=triangles('models/cad_bracket/meshes/'+s['foot_component']+'.stl');shank=triangles('models/cad_bracket/meshes/'+s['shank_component']+'.stl')+lower-pin
 for col,deg in enumerate((s['bounds'][0]['clear_deg'],0.,s['bounds'][1]['clear_deg'])):
  ax=axes[row,col];q=math.radians(deg);R=np.array([[math.cos(q),0,math.sin(q)],[0,1,0],[-math.sin(q),0,math.cos(q)]]);rot=foot@R.T
  ax.add_collection(PolyCollection(shank[:,:,[0,2]]*1000,facecolors='#b3bdc5',edgecolors='none',alpha=.15));ax.add_collection(PolyCollection(rot[:,:,[0,2]]*1000,facecolors='#1e9eac',edgecolors='none',alpha=.3));ax.plot(0,0,'o',color='#c23c34',ms=6)
  sole=np.array([[-.0265,0,-.0185],[.0265,0,-.0185]])@R.T;ax.plot(sole[:,0]*1000,sole[:,2]*1000,color='black',lw=2)
  ax.set(xlim=(-40,40),ylim=(-40,45),aspect='equal',title=f"{'Front left' if leg=='fl' else 'Back left'}: {deg:+.2f} deg",xlabel='Robot X relative to pin (mm)',ylabel='Robot Z relative to pin (mm)');ax.grid(alpha=.15)
fig.suptitle('CAD-derived free-foot travel: bracket interference bounds',fontsize=15);fig.text(.5,.012,'Gray: lower bracket. Teal: passive foot. Black: sole. Red: pin. Side projection only; limits computed with exact 3D STEP intersections.',ha='center',fontsize=9);fig.tight_layout(rect=[0,.035,1,.95]);fig.savefig(out/'cad_angular_limits.png',dpi=170)

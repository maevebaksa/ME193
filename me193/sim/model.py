"""One dimensional specification generates both MJCF and exchange URDF.

All dimensions and inertias here are provisional, not measurements of ME193.
"""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as ET

MODEL_ID = 'me193-provisional-v1'
LEGS = ('fl', 'fr', 'rl', 'rr')
JOINTS = tuple(n for leg in LEGS for n in (leg+'_hip', leg+'_knee')) + ('arm_l','arm_r')
DEFAULT_SPEC = dict(model_id=MODEL_ID, provisional=True, body_length=.30, body_width=.16,
                    body_height=.06, body_mass=1.0, upper_length=.12, lower_length=.12,
                    link_width=.022, link_mass=.08, foot_radius=.018, torque_limit=1.8)

def fk(hip, knee, upper=.12, lower=.12):
    """Foot x,z relative to hip, +z up; revolute axes +y."""
    return (-upper*math.sin(hip)-lower*math.sin(hip+knee),
            -upper*math.cos(hip)-lower*math.cos(hip+knee))

def ik(x, z, upper=.12, lower=.12, bend=1):
    c=(x*x+z*z-upper*upper-lower*lower)/(2*upper*lower)
    if abs(c)>1+1e-9:
        raise ValueError('Foot target outside reachable workspace')
    knee=bend*math.acos(max(-1,min(1,c)))
    hip=math.atan2(-x,-z)-math.atan2(lower*math.sin(knee),upper+lower*math.cos(knee))
    return hip,knee

def box_inertia(m,x,y,z):
    return (m*(y*y+z*z)/12,m*(x*x+z*z)/12,m*(x*x+y*y)/12)

def write_models(out='models', spec=None):
    s=dict(DEFAULT_SPEC, **(spec or {})); out=Path(out);out.mkdir(parents=True,exist_ok=True)
    L,W,H=s['body_length'],s['body_width'],s['body_height']; a,b=s['upper_length'],s['lower_length']; w=s['link_width']; mass=s['link_mass']
    root=ET.Element('mujoco',model=s['model_id'])
    ET.SubElement(root,'compiler',angle='radian',inertiafromgeom='true')
    ET.SubElement(root,'option',timestep='0.004',gravity='0 0 -9.81',integrator='implicitfast')
    visual=ET.SubElement(root,'visual'); ET.SubElement(visual,'global',offwidth='960',offheight='640')
    default=ET.SubElement(root,'default')
    ET.SubElement(default,'joint',damping='0.12',armature='0.005',limited='true')
    ET.SubElement(default,'geom',friction='0.9 0.01 0.001',condim='3',rgba='0.15 0.65 0.72 1')
    world=ET.SubElement(root,'worldbody');ET.SubElement(world,'light',pos='0 -2 3',dir='0 0 -1',diffuse='.8 .8 .8')
    ET.SubElement(world,'geom',name='ground',type='plane',size='0 0 .1',rgba='.16 .19 .25 1')
    body=ET.SubElement(world,'body',name='base',pos=f'0 0 {a+b+.04}')
    ET.SubElement(body,'freejoint',name='root')
    ET.SubElement(body,'geom',name='chassis',type='box',size=f'{L/2} {W/2} {H/2}',mass=str(s['body_mass']))
    for leg in LEGS:
        x=(1 if leg[0]=='f' else -1)*L*.4;y=(1 if leg[1]=='l' else -1)*(W/2+.012)
        upper=ET.SubElement(body,'body',name=leg+'_upper',pos=f'{x} {y} 0')
        ET.SubElement(upper,'joint',name=leg+'_hip',axis='0 1 0',range='-1.2 1.2')
        ET.SubElement(upper,'geom',name=leg+'_upper_geom',type='box',pos=f'0 0 {-a/2}',size=f'{w/2} {w/2} {a/2}',mass=str(mass))
        lower=ET.SubElement(upper,'body',name=leg+'_lower',pos=f'0 0 {-a}')
        ET.SubElement(lower,'joint',name=leg+'_knee',axis='0 1 0',range='-0.1 2.2')
        ET.SubElement(lower,'geom',name=leg+'_lower_geom',type='box',pos=f'0 0 {-b/2}',size=f'{w/2} {w/2} {b/2}',mass=str(mass))
        ET.SubElement(lower,'geom',name=leg+'_foot',type='sphere',pos=f'0 0 {-b}',size=str(s['foot_radius']),mass='.015',rgba='.95 .65 .2 1')
        ET.SubElement(lower,'site',name=leg+'_toe',pos=f'0 0 {-b}',size='.004')
    arm=ET.SubElement(body,'body',name='arm_upper',pos=f'{L/2} 0 .04')
    ET.SubElement(arm,'joint',name='arm_l',axis='0 1 0',range='-.7 .7')
    ET.SubElement(arm,'geom',type='box',pos='.04 0 0',size='.04 .008 .008',mass='.04',rgba='.85 .4 .4 1')
    forearm=ET.SubElement(arm,'body',name='arm_lower',pos='.08 0 0')
    ET.SubElement(forearm,'joint',name='arm_r',axis='0 1 0',range='-.7 .7')
    ET.SubElement(forearm,'geom',type='box',pos='.04 0 0',size='.04 .008 .008',mass='.04',rgba='.85 .4 .4 1')
    gripper=ET.SubElement(forearm,'body',name='soft_gripper',pos='.08 0 0')
    ET.SubElement(gripper,'geom',type='box',size='.02 .025 .025',mass='.025',rgba='.85 .7 .85 1')
    actuators=ET.SubElement(root,'actuator')
    for name in JOINTS:
        lim='-1.2 1.2' if name.endswith('hip') else ('-.1 2.2' if name.endswith('knee') else '-.7 .7')
        ET.SubElement(actuators,'position',name=name,joint=name,kp='28',kv='1.2',ctrlrange=lim,forcerange=f'-{s["torque_limit"]} {s["torque_limit"]}')
    ET.indent(root);ET.ElementTree(root).write(out/'robot.xml',encoding='unicode')
    robot=ET.Element('robot',name=s['model_id'])
    def link(name,m,xyz,origin=(0,0,0)):
        link=ET.SubElement(robot,'link',name=name); inert=ET.SubElement(link,'inertial')
        ET.SubElement(inert,'origin',xyz=' '.join(map(str,origin)));ET.SubElement(inert,'mass',value=str(m))
        ix,iy,iz=box_inertia(m,*xyz); ET.SubElement(inert,'inertia',ixx=str(ix),iyy=str(iy),izz=str(iz),ixy='0',ixz='0',iyz='0')
        for kind in ('visual','collision'):
            elem=ET.SubElement(link,kind);ET.SubElement(elem,'origin',xyz=' '.join(map(str,origin))); geom=ET.SubElement(elem,'geometry');ET.SubElement(geom,'box',size=' '.join(map(str,xyz)))
        return link
    def joint(name,parent,child,xyz,limits,axis='0 1 0'):
        j=ET.SubElement(robot,'joint',name=name,type='revolute');ET.SubElement(j,'parent',link=parent);ET.SubElement(j,'child',link=child);ET.SubElement(j,'origin',xyz=' '.join(map(str,xyz)));ET.SubElement(j,'axis',xyz=axis);ET.SubElement(j,'limit',lower=str(limits[0]),upper=str(limits[1]),effort=str(s['torque_limit']),velocity='4.2');ET.SubElement(j,'dynamics',damping='.12')
    link('base',s['body_mass'],(L,W,H))
    for leg in LEGS:
        link(leg+'_upper',mass,(w,w,a),(0,0,-a/2));low=link(leg+'_lower',mass,(w,w,b),(0,0,-b/2))
        # Foot has its own link so URDF inertial properties match MJCF exactly.
        foot=ET.SubElement(robot,'link',name=leg+'_foot'); inert=ET.SubElement(foot,'inertial');ET.SubElement(inert,'mass',value='.015');I=.4*.015*s['foot_radius']**2;ET.SubElement(inert,'inertia',ixx=str(I),iyy=str(I),izz=str(I),ixy='0',ixz='0',iyz='0')
        for kind in ('visual','collision'):
            geom=ET.SubElement(ET.SubElement(foot,kind),'geometry');ET.SubElement(geom,'sphere',radius=str(s['foot_radius']))
        j=ET.SubElement(robot,'joint',name=leg+'_foot_fixed',type='fixed');ET.SubElement(j,'parent',link=leg+'_lower');ET.SubElement(j,'child',link=leg+'_foot');ET.SubElement(j,'origin',xyz=f'0 0 {-b}')
        joint(leg+'_hip','base',leg+'_upper',((1 if leg[0]=='f' else -1)*L*.4,(1 if leg[1]=='l' else -1)*(W/2+.012),0),(-1.2,1.2))
        joint(leg+'_knee',leg+'_upper',leg+'_lower',(0,0,-a),(-.1,2.2))
    link('arm_upper',.04,(.08,.016,.016),(.04,0,0));joint('arm_l','base','arm_upper',(L/2,0,.04),(-.7,.7))
    link('arm_lower',.04,(.08,.016,.016),(.04,0,0));joint('arm_r','arm_upper','arm_lower',(.08,0,0),(-.7,.7))
    link('soft_gripper',.025,(.04,.05,.05));j=ET.SubElement(robot,'joint',name='gripper_fixed',type='fixed');ET.SubElement(j,'parent',link='arm_lower');ET.SubElement(j,'child',link='soft_gripper');ET.SubElement(j,'origin',xyz='.08 0 0')
    ET.indent(robot);ET.ElementTree(robot).write(out/'robot.urdf',encoding='unicode')
    (out/'spec.json').write_text(json.dumps(s,indent=2)+'\n')
    return out/'robot.xml'

if __name__=='__main__':
    write_models()

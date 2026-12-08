"""CAD-frame planar FK/IK, including each assembly's unequal neutral angles."""
import math
import numpy as np

def rotation_y(angle):
    if not isinstance(angle,(int,float,np.integer,np.floating)) or not math.isfinite(angle):raise ValueError('Joint angle must be finite')
    c,s=math.cos(angle),math.sin(angle)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])

def fk(profile,leg,hip_rad=0.,knee_rad=0.):
    """Return profile endpoint in base meters: pin center for passive-foot models, centroid for legacy rigid feet."""
    item=profile['legs'][leg];origin=np.array(item['hip_origin_m']);upper=np.array(item['knee_vector_m']);lower=np.array(item['toe_vector_m'])
    return origin+rotation_y(hip_rad)@(upper+rotation_y(knee_rad)@lower)

def ik(profile,leg,target_m,reference=(0.,0.),enforce_limits=True):
    """Solve the profile endpoint target; select branch nearest the given reference.

    All hinge axes are parallel +Y, so lateral position cannot be controlled.
    Reachable geometry does not imply a collision-free or hardware-safe pose.
    """
    target_input=np.asarray(target_m,dtype=float);reference=np.asarray(reference,dtype=float)
    if target_input.shape!=(3,) or not np.isfinite(target_input).all():raise ValueError('Target must have three finite coordinates')
    if reference.shape!=(2,) or not np.isfinite(reference).all():raise ValueError('Reference must have two finite angles')
    item=profile['legs'][leg];target=target_input-np.array(item['hip_origin_m']);v1=np.array(item['knee_vector_m']);v2=np.array(item['toe_vector_m'])
    if abs(target[1]-v1[1]-v2[1])>1e-5:raise ValueError('Target leaves this leg sagittal plane')
    a=complex(v1[0],v1[2]);b=complex(v2[0],v2[2]);p=complex(target[0],target[2]);l1,l2=abs(a),abs(b)
    c=(abs(p)**2-l1*l1-l2*l2)/(2*l1*l2)
    if abs(c)>1+1e-8:raise ValueError('Target outside reachable workspace')
    angle=math.acos(max(-1,min(1,c)));phi=math.atan2(b.imag,b.real)-math.atan2(a.imag,a.real);solutions=[]
    wrap=lambda x:(x+math.pi)%(2*math.pi)-math.pi
    for branch in (-1,1):
        q2=wrap(phi+branch*angle);summed=a+b*complex(math.cos(q2),-math.sin(q2));q1=wrap(math.atan2(summed.imag,summed.real)-math.atan2(p.imag,p.real))
        if enforce_limits:
            if any(not profile['joints'][name]['min_rad']<=value<=profile['joints'][name]['max_rad'] for name,value in ((item['hip_joint'],q1),(item['knee_joint'],q2))):continue
        solutions.append((q1,q2))
    if not solutions:raise ValueError('Reachable target violates configured joint limits')
    return min(solutions,key=lambda q:sum(wrap(v-r)**2 for v,r in zip(q,reference)))

"""Bound outward-v2 trajectory targets in foot space, not independent joint space.

Each emitted foot target lies on the segment between its current and requested
position. This prevents target-depth overshoot from unequal hip/knee slew. It is
not contact-aware planning or a stability guarantee: actual servo interpolation,
tracking, passive feet, load and ground contact still require hardware testing.
"""
import math

from me193.leg_coordinates import MODEL_ID, UPPER_M, LOWER_M, planar_fk, planar_ik


def _number(value, name):
    if type(value) not in (int,float) or not math.isfinite(value):
        raise ValueError(name+' must be finite')
    return float(value)


def _check_joint(config, name, value):
    value=_number(value,name)
    joint=config['joints'][name]
    electrical=joint['zero_deg']+joint['direction']*math.degrees(value)
    if not joint['min_rad']-1e-10<=value<=joint['max_rad']+1e-10 or not -1e-8<=electrical<=240+1e-8:
        raise ValueError(name+' is outside configured/electrical travel')
    return value


def _connected_reach(start, delta):
    """Stop before entering the unreachable disk between unequal link lengths."""
    a=sum(v*v for v in delta)
    if a<1e-28:return 1.
    b=2*sum(x*v for x,v in zip(start,delta))
    inner=abs(LOWER_M-UPPER_M)
    c=sum(x*x for x in start)-inner*inner
    discriminant=b*b-4*a*c
    if discriminant<=0:return 1.
    entry=(-b-math.sqrt(discriminant))/(2*a)
    exit=(-b+math.sqrt(discriminant))/(2*a)
    if exit>0 and entry<1:
        return max(0.,entry-1e-10)
    return 1.


def slew_foot_targets(config, current_positions, desired_positions, dt, rate_rad_s, *, inverted=False):
    """Return coordinated hip/knee targets with per-joint rate bounds.

    Both legs' local coordinates point outward, so the same planar solve applies
    to front and rear. Requested non-leg joints pass through unchanged. A partial
    leg request fills the other joint from current_positions and returns the pair.
    A branch change requires an explicit Stand command;
    this function never jumps to the opposite IK branch.
    """
    if config.get('model_id')!=MODEL_ID:
        raise ValueError('Foot-space transitions require the outward120-v2 model')
    dt=_number(dt,'dt');rate=_number(rate_rad_s,'rate_rad_s')
    if dt<0 or rate<=0:raise ValueError('dt must be nonnegative and rate_rad_s positive')
    sign = -1 if inverted else 1
    maximum=dt*rate
    if not math.isfinite(maximum):raise ValueError('Joint step bound must be finite')
    result={name:_check_joint(config,name,value) for name,value in desired_positions.items()}
    for leg in ('fl','fr','rl','rr'):
        names=(leg+'_hip',leg+'_knee')
        if not any(name in desired_positions for name in names):continue
        current=tuple(_check_joint(config,name,current_positions[name]) for name in names)
        target=tuple(result.get(name,current[index]) for index,name in enumerate(names))
        if inverted and not -math.pi<=current[1]<0:
            raise ValueError(leg+': use inverted Trot Stand first')
        if not inverted and (current[1]<-1e-9 or current[1]>math.pi+1e-9):
            raise ValueError(leg+': current knee is not on the positive-fold branch; complete Stand before gait motion')
        if inverted and not -math.pi<=target[1]<0:
            raise ValueError(leg+': inverted gait requires a negative knee')
        if not inverted and (target[1]<0 or target[1]>math.pi):
            raise ValueError(leg+': requested knee must stay on the positive-fold branch')
        if maximum==0 or max(abs(a-b) for a,b in zip(current,target))<1e-12:
            result.update(zip(names,current));continue
        start=planar_fk(*current);finish=planar_fk(*target)
        delta=tuple(b-a for a,b in zip(start,finish))
        prefix=_connected_reach(start,delta)
        def candidate(alpha):
            point=tuple(a+alpha*v for a,v in zip(start,delta))
            try:
                hip,knee=planar_ik(point[0],sign*point[1])
                hip,knee=sign*hip,sign*knee
                hip+=round((current[0]-hip)/(2*math.pi))*2*math.pi
                values=(hip,knee)
                for name,value,previous in zip(names,values,current):
                    _check_joint(config,name,value)
                    if abs(value-previous)>maximum+1e-12:return None
                return values
            except ValueError:return None
        # Find the first infeasible interval; never select a later IK island.
        low=0.;best=current;high=None
        for index in range(1,33):
            alpha=prefix*index/32
            values=candidate(alpha)
            if values is None:
                high=alpha;break
            low=alpha;best=values
        if high is not None:
            for _ in range(45):
                middle=(low+high)/2;values=candidate(middle)
                if values is None:high=middle
                else:low=middle;best=values
        if low<=1e-14:
            raise ValueError(leg+': no connected foot-space step fits the limits; complete Stand or choose another gait')
        result.update(zip(names,best))
    return result

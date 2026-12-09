"""Hardware local-outward coordinates. No NumPy, simulator or CAD dependency."""
import math

MODEL_ID='me193-hardware-outward120-v2'
LEG_OUTWARD_SIGN={'fl':1,'fr':1,'rl':-1,'rr':-1}
UPPER_M=0.1411048487830745
LOWER_M=0.16200000001359052

def outward_sign(leg):
    if leg not in LEG_OUTWARD_SIGN:raise ValueError('Unknown leg')
    return LEG_OUTWARD_SIGN[leg]

def _finite(*values):
    if not all(type(v) in (int,float) and math.isfinite(v) for v in values):
        raise ValueError('Coordinates and lengths must be finite numbers')

def local_to_robot_x(leg,x):
    _finite(x)
    return outward_sign(leg)*x

def robot_to_local_x(leg,x):
    return local_to_robot_x(leg,x)

def planar_fk(hip,knee,upper=UPPER_M,lower=LOWER_M):
    _finite(hip,knee,upper,lower)
    if min(upper,lower)<=0:raise ValueError('Link lengths must be positive')
    return (upper*math.cos(hip)+lower*math.cos(hip+knee),
            upper*math.sin(hip)+lower*math.sin(hip+knee))

def planar_ik(outward,down,upper=UPPER_M,lower=LOWER_M):
    """Positive knee branch; both zero-angle links point locally outward."""
    _finite(outward,down,upper,lower)
    if min(upper,lower)<=0:raise ValueError('Link lengths must be positive')
    cosine=(outward*outward+down*down-upper*upper-lower*lower)/(2*upper*lower)
    if abs(cosine)>1+1e-10:raise ValueError('Foot target is outside reachable workspace')
    knee=math.acos(max(-1.,min(1.,cosine)))
    hip=math.atan2(down,outward)-math.atan2(lower*math.sin(knee),upper+lower*math.cos(knee))
    return hip,knee

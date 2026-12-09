"""Hardware standing reference, independent of CAD and walking gait phases."""
import math

FORWARD120_MODEL = 'me193-hardware-forward120-v1'
# Mean CAD link lengths in the XZ plane; no CAD assembly reference angles.
UPPER_M = 0.1411048487830745
LOWER_M = 0.16200000001359052


def forward120_ik(x_m, down_m):
    """Positive hip rotates down from forward; positive knee bends further down."""
    if not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in (x_m,down_m)):
        raise ValueError('Foot coordinates must be finite')
    c=(x_m*x_m+down_m*down_m-UPPER_M**2-LOWER_M**2)/(2*UPPER_M*LOWER_M)
    if not -1 <= c <= 1:raise ValueError('Foot target is outside reachable workspace')
    knee=math.acos(c)
    hip=math.atan2(down_m,x_m)-math.atan2(LOWER_M*math.sin(knee),UPPER_M+LOWER_M*math.cos(knee))
    if any(abs(q)>math.radians(120) for q in (hip,knee)):
        raise ValueError('Foot target exceeds nominal electrical travel')
    return hip,knee


def standing_pose(config):
    # The owner identified RL as the correctly oriented reference. Its observed
    # starting pose was approximately -25 hip / +20 knee degrees from center.
    # Apply identical logical offsets through each joint's calibrated direction.
    positions = dict.fromkeys(config['joints'], 0.)
    hip,knee = forward120_ik(0.,.20) if config.get('model_id')==FORWARD120_MODEL else (math.radians(-25),math.radians(20))
    for leg in ('fl', 'fr', 'rl', 'rr'):
        positions[leg + '_hip'] = hip
        positions[leg + '_knee'] = knee
    for name, value in positions.items():
        joint = config['joints'][name]
        if not joint['min_rad'] <= value <= joint['max_rad']:
            raise ValueError(f'Standing pose exceeds the calibrated limit for {name}; no pose was started')
    return positions

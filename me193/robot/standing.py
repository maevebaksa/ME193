"""Hardware standing reference, independent of CAD and walking gait phases."""
import math

from me193.foot_diagnostics import apply_trims
from me193.leg_coordinates import MODEL_ID,UPPER_M,LOWER_M,planar_ik
FORWARD120_MODEL = MODEL_ID


def forward120_ik(x_m, down_m):
    """Positive hip rotates down from forward; positive knee bends further down."""
    if not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in (x_m,down_m)):
        raise ValueError('Foot coordinates must be finite')
    hip,knee=planar_ik(x_m,down_m)
    if any(abs(q)>math.radians(120) for q in (hip,knee)):
        raise ValueError('Foot target exceeds nominal electrical travel')
    return hip,knee


def standing_pose(config):
    # The owner identified RL as the correctly oriented reference. Its observed
    # starting pose was approximately -25 hip / +20 knee degrees from center.
    # Apply identical logical offsets through each joint's calibrated direction.
    positions = dict.fromkeys(config['joints'], 0.)
    hip,knee = forward120_ik(0.,.20) if config.get('model_id') in (FORWARD120_MODEL,'me193-hardware-forward120-v1') else (math.radians(-25),math.radians(20))
    for leg in ('fl', 'fr', 'rl', 'rr'):
        positions[leg + '_hip'] = hip
        positions[leg + '_knee'] = knee
    apply_trims(config, positions)
    for name, value in positions.items():
        joint = config['joints'][name]
        if not joint['min_rad'] <= value <= joint['max_rad']:
            raise ValueError(f'Standing pose exceeds the calibrated limit for {name}; no pose was started')
    return positions

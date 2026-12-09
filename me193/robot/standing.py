"""Hardware standing reference, independent of CAD and walking gait phases."""
import math


def standing_pose(config):
    # The owner identified RL as the correctly oriented reference. Its observed
    # starting pose was approximately -25 hip / +20 knee degrees from center.
    # Apply identical logical offsets through each joint's calibrated direction.
    positions = dict.fromkeys(config['joints'], 0.)
    for leg in ('fl', 'fr', 'rl', 'rr'):
        positions[leg + '_hip'] = math.radians(-25)
        positions[leg + '_knee'] = math.radians(20)
    for name, value in positions.items():
        joint = config['joints'][name]
        if not joint['min_rad'] <= value <= joint['max_rad']:
            raise ValueError(f'Standing pose exceeds the calibrated limit for {name}; no pose was started')
    return positions

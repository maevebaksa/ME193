"""Hardware standing reference, independent of CAD and walking gait phases."""
import math

from me193.foot_diagnostics import apply_trims
from me193.leg_coordinates import MODEL_ID,UPPER_M,LOWER_M,planar_ik,planar_fk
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


def trot_stance(config, gait):
    """Only command the legs. Phase zero must be a four-foot support pose."""
    from me193.foot_diagnostics import LEGS
    from me193.shared import sample_gait
    if not gait or config.get('model_id') != MODEL_ID:
        raise ValueError('No compatible trot installed')
    sample = sample_gait(gait, 0.)
    pose = {n:sample[n] for leg in LEGS for n in (leg+'_hip',leg+'_knee')}
    depths = [planar_fk(pose[l+'_hip'],pose[l+'_knee'])[1] for l in LEGS]
    if max(depths)-min(depths) > .0001:
        raise ValueError('Trot does not start with all feet level')
    apply_trims(config,pose)
    return pose


DANCE_26 = 'hardware-outward120-inverted-wide'


def dance_pose(config, sway=0., bow=0., height=0., *, gait=None):
    """Vary leg depth without sliding the feet away from their stance locations."""
    if config.get('model_id') != MODEL_ID:
        raise ValueError('Dance requires the outward120 robot')
    from me193.foot_diagnostics import LEGS
    inverted = gait is not None
    if inverted:
        if gait['id'] != DANCE_26:
            raise ValueError('Select 26 Inverted wide D for inverted Dance')
        # Phase zero already includes foot trims. FR is physical left when inverted.
        base = trot_stance(config, gait)
        sway = -sway
    strength = abs(sway) + abs(bow)
    scale = .014 / max(1., strength)
    lift = .020 * height
    if inverted:
        # The widest foot has only ~5 mm of extension left at -5 mm trim.
        # Lower the body as needed to preserve tilt and keep that foot in reach.
        lift = min(.004 * height if height > 0 else lift, .004 - scale * strength)
    pose = {}
    for leg in LEGS:
        tilt = (sway if leg[1] == 'l' else -sway) + (bow if leg[0] == 'r' else -bow)
        hip, knee = leg+'_hip', leg+'_knee'
        offset = lift + scale * tilt
        if inverted:
            x, down = planar_fk(base[hip], base[knee])
            if offset == 0:
                pose[hip], pose[knee] = base[hip], base[knee]
            else:
                h, k = forward120_ik(x, -down + offset)
                pose[hip], pose[knee] = -h, -k
        else:
            pose[hip], pose[knee] = forward120_ik(0., .200 + offset)
    if not inverted:
        apply_trims(config, pose)
    for name, value in pose.items():
        joint = config['joints'][name]
        angle = joint['zero_deg'] + joint['direction'] * math.degrees(value)
        if not joint['min_rad'] <= value <= joint['max_rad'] or not 0 <= angle <= 240:
            raise ValueError(f'Dance exceeds calibrated travel for {name}')
    return pose

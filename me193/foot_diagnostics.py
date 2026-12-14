"""Outward120 foot adjustments and stationary diagnostic trajectories."""
import math

from me193.leg_coordinates import MODEL_ID, LEG_OUTWARD_SIGN, planar_fk, planar_ik

LEGS = tuple(LEG_OUTWARD_SIGN)


def apply_trims(config, targets):
    """Positive millimetres lift the foot, preserving its local horizontal target."""
    if config.get('model_id') != MODEL_ID:
        return
    for leg, mm in config.get('foot_lift_mm', {}).items():
        hip, knee = leg + '_hip', leg + '_knee'
        if not mm or hip not in targets or knee not in targets:
            continue
        x, down = planar_fk(targets[hip], targets[knee])
        sign = -1 if targets[knee]<0 else 1
        h,k = planar_ik(x, sign*down - mm / 1000)
        targets[hip], targets[knee] = sign*h,sign*k


def lift_test(leg):
    """One second grounded, two up, one held, two down at full speed."""
    if leg not in LEGS:
        raise ValueError('Unknown leg')
    frames = []
    for i in range(60):
        t = i / 10
        progress = max(0., min(1., (t - 1) / 2, (6 - t) / 2))
        lift = .003 * (1 - math.cos(math.pi * progress))
        positions = {}
        for limb in LEGS:
            hip, knee = planar_ik(0., .20 - (lift if limb == leg else 0.))
            positions[limb + '_hip'] = hip
            positions[limb + '_knee'] = knee
        frames.append(dict(phase=i / 60, positions=positions))
    joints = {}
    for name, center in frames[0]['positions'].items():
        amplitude = max(abs(frame['positions'][name] - center) for frame in frames)
        joints[name] = dict(offset_rad=center, amplitude_rad=amplitude, phase_rad=0.)
    label = {'rl':'BL', 'rr':'BR'}.get(leg, leg.upper())
    return dict(schema_version=1, model_id=MODEL_ID, id='stationary-lift-' + leg,
                name=f'Lift test - {label} only (6 mm)', frequency_hz=1/6,
                metadata=dict(allow_turning=False, target_slew_rad_s=.35),
                trajectory=dict(period_s=6, frames=frames), joints=joints)

"""Replay the shipped 08 and 17 trajectories at half speed with Adaptive tracking."""
import json
from itertools import product
from multiprocessing import Pool

from scripts.optimize_roll import ROOT, SOURCE


def compare(case):
    from scripts import bare_leg_sim
    from scripts.trot_replay import Replay

    slug, friction = case
    gait = json.loads(SOURCE.with_name(slug + '.json').read_text())
    replay = Replay(gait, .5)
    result = bare_leg_sim.run_trial(
        gait, scale=.5, mu=friction, duration=31.2, settle=1.2,
        tip_dir=ROOT/'artifacts/tonight', controller=replay,
    )
    row = dict(gait=slug, friction=friction, speed_cm_s=100*result['speed_m_s'],
               roll_range_deg=result['roll_max_deg']-result['roll_min_deg'],
               drift_cm=100*result['signed_drift_m'], min_scale_factor=replay.low,
               fault=bool(replay.runtime.tracking.fault), fallen=result['fallen'],
               collision_s=result['self_collision_time_s'],
               unexpected_contact_s=result['unintended_ground_contact_time_s'])
    for metric in ('torque_rms_nm', 'torque_peak_nm'):
        for joint in ('hip', 'knee'):
            row[joint+'_'+metric] = max(value for name, value in result[metric].items()
                                        if name.endswith('_'+joint))
    return row


if __name__ == '__main__':
    with Pool(4) as pool:
        for row in pool.imap(compare, product(('quick-trot', 'stride-trot'), (.8, 1.2))):
            print(json.dumps(row), flush=True)

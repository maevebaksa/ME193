"""Compare straight trotting paths against 08 at half speed on fixed tips."""
import argparse
import json
import math
import multiprocessing as mp
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from me193.leg_coordinates import planar_fk, planar_ik
from me193.shared import validate_gait

SOURCE = ROOT/'gaits/forward120/quick-trot.json'
# Trial parameters in order: horizontal travel, lift, depth and center (mm),
# cadence ratio, optional stance fraction, lift exponent, vertical frame shift,
# and optional alternating depth coefficient (mm) and phase (cycles).
# Preserve indices so earlier comparisons can be replayed.
GRID = [None] + [(width, lift, 247, 92, 1, 0, 1, 0)
                 for width in (80,74,68,62) for lift in (12,10,8)]
# Alternative swing with matched ground speed at touchdown and liftoff.
GRID += [(width, lift, 247, 92, 1, duty, 1, 0)
         for width in (80,70) for lift in (10,8) for duty in (.56,.62,.68)]
GRID += [(80, lift, depth, center, 1, 0, shape, 0)
         for center in (92,82,72) for depth in (247,250)
         for lift,shape in ((14,.7),(16,1),(13,.55),(16,1.25),(14,1))]
GRID += [(width, lift, 247, 92, rate, 0, 1, 0)
         for rate in (.85,1.1,1.2,1.3) for width in (80,68,56) for lift in (14,11)]
GRID += [(80, lift, 247, center, 1, 0, 1, shift)
         for center in (92,100) for lift in (12,14,16) for shift in (-4,-2,2,4)]
GRID += [(80, lift, 247, 92, 1, 0, 1, shift)
         for lift in (12,14,16,18,20) for shift in (-3,-4,-5,-6,-7,-8)]
GRID += [(width, lift, 247, center, 1, 0, 1, -4)
         for width in (80,74,68,62) for center in (84,92,100) for lift in (14,15,16)]
GRID += [(*GRID[idx], amp, angle/8)
         for idx in (134,147) for amp in (1.5,3) for angle in range(8)]
GRID += [(80, lift, 247, center, 1, 0, 1, -4, amp, .75)
         for center in (76,80,84,88) for lift in (13,14,15,16) for amp in (1.,2.)]
GRID += [(80, lift, 247, center, 1, 0, 1, -4, amp, phase)
         for center in (78,82,86) for lift in (13,14) for amp in (1.75,2.25) for phase in (.71,.75,.79)]


WINNER = 237
FINALISTS = (0, WINNER, 243)


def build(params):
    gait = json.loads(SOURCE.read_text())
    if params is None:
        return gait
    width, lift, depth, center, rate, duty, shape, delay, *bias = params
    frames = gait['trajectory']['frames']
    for leg in ('fl','fr','rl','rr'):
        hip, knee = leg+'_hip', leg+'_knee'
        heights = [planar_fk(f['positions'][hip],f['positions'][knee])[1] for f in frames]
        for i, f in enumerate(frames):
            p = f['positions']
            x, z = planar_fk(p[hip],p[knee])
            a = (1000*x-92)/80
            if not duty:
                z = heights[(i+delay) % len(frames)]
            h = max(0., (247-1000*z)/14)
            if duty:
                phase = (f['phase'] + (.5 if leg in ('fr','rl') else 0)
                         - (delay if leg[0]=='r' else 0)) % 1
                u = max(0., (phase-duty)/(1-duty))
                advance = u - math.sin(2*math.pi*u)/(2*math.pi)
                a = (.5*duty-phase+advance)/(.96*duty)
                if leg[0]=='r':
                    a = -a
                h = math.sin(math.pi*u)**2
            p[hip],p[knee] = planar_ik((center+width*a)/1000,(depth-lift*h**shape)/1000)
    if delay < 0:
        # Preserve level Trot Stand by starting after the delayed touchdown.
        poses = [f['positions'] for f in frames]
        for i, f in enumerate(frames):
            f['positions'] = poses[(i-delay) % len(frames)]
    if bias:
        amp, phase = bias
        for f in frames:
            u = f['phase']
            extra = amp * math.sin(2*math.pi*(u+phase)) * math.sin(2*math.pi*u)**2
            for l in ('fl','fr','rl','rr'):
                p = f['positions']
                h,k = l+'_hip',l+'_knee'
                x,z = planar_fk(p[h],p[k])
                p[h],p[k] = planar_ik(x,z + (.001 if l[1]=='l' else -.001)*extra)
    for n in gait['joints']:
        v = [f['positions'][n] for f in frames]
        gait['joints'][n].update(offset_rad=(min(v)+max(v))/2, amplitude_rad=(max(v)-min(v))/2)
    gait['metadata'].update(source_gait_id=gait['id'], frequency_multiplier=rate,
                            outward_mm=[center-width/2, center+width/2],
                            stance_mm=depth, lift_mm=lift, horizontal_lead_frames=-delay,
                            depth_coefficient_mm=bias[0] if bias else 0,
                            depth_phase_cycles=bias[1] if bias else 0,
                            hardware_validated=False)
    # Never expose a modified trajectory under the known-good 08 ID.
    if params == GRID[WINNER]:
        gait.update(id='hardware-outward120-low-roll', name='Low roll')
    else:
        gait.update(id='research-roll-trial', name='Research only')
    gait['frequency_hz'] *= rate
    gait['trajectory']['period_s'] = 1/gait['frequency_hz']
    return validate_gait(gait)


def trial(args):
    index, mu, seconds, adaptive = args
    from scripts import bare_leg_sim as sim
    g = build(GRID[index])
    replay = None
    if adaptive:
        from scripts.trot_replay import Replay
        replay = Replay(g,.5)
    r = sim.run_trial(g,scale=.5,mu=mu,duration=1.2+seconds,settle=1.2,tip_dir=ROOT/'artifacts/tonight',controller=replay)
    return dict(i=index,mu=mu,roll=r['roll_max_deg']-r['roll_min_deg'],
                tilt=r['body_tilt_peak_deg'],speed=100*r['speed_m_s'],drift=100*r['signed_drift_m'],
                slip=r['slip_distance_m']/max(.001,r['distance_m']),track=r['tracking_peak_deg'],
                yaw=r['heading_change_deg'],low=replay.low if replay else 1.,
                force=max(r['normal_peak_N'].values()),bad=bool((replay and replay.runtime.tracking.fault) or r['fallen'] or r['self_collision_time_s'] or r['unintended_ground_contact_time_s']))


def run(indices, surfaces, seconds, output, adaptive=False):
    with mp.Pool(4) as pool, open(output,'w') as stream:
        for row in pool.imap_unordered(trial, [(i,m,seconds,adaptive) for i in indices for m in surfaces]):
            print(json.dumps(row),file=stream,flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['build','screen','compare'])
    args = parser.parse_args()
    if args.action == 'build':
        SOURCE.with_name('low-roll.json').write_text(
            json.dumps(build(GRID[WINNER]), indent=2)+'\n', encoding='utf8')
    elif args.action == 'screen':
        run(range(len(GRID)), (.8,1.2), 5.3, ROOT/'artifacts/roll_screen.jsonl')
    else:
        run(FINALISTS, (.6,.8,1.,1.2,1.4), 30, ROOT/'artifacts/roll_compare.jsonl', adaptive=True)

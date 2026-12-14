"""Resumable fixed-tip search. Run with python -m scripts.overnight_roll --until <ISO timestamp>."""
import argparse
import hashlib
import json
import math
import multiprocessing as mp
import os
import random
import time
from datetime import datetime
from itertools import count

from scripts.optimize_roll import ROOT, SOURCE, build
from me193.shared import validate_gait
from me193.gait_catalog import compatible

OUT = ROOT/'artifacts/overnight_roll'
SURFACES = (.6,.8,1.,1.2,1.4)
STAGES = ((6,(.8,1.2)), (20,(.8,1.2)), (30,SURFACES), (60,(.8,1.2)))
# travel, lift, depth, center, cadence ratio, horizontal lead in keyframes,
# alternating correction, phase, rear lead adjustment, rear lift adjustment.
SEED = (80,13,247,78,1,4,2.25,.75,0,0)
BOUNDS = ((64,86),(11,17),(242,251),(70,94),(.94,1.15),(3,6),(0,3),(.67,.83),(-2,2),(-2,2))


def make(params):
    if isinstance(params,str):
        filename = {'08':'quick-trot','14':'low-roll'}[params]
        return json.loads(SOURCE.with_name(filename+'.json').read_text())
    w,lift,z,c,rate,lead,amp,phase,rear,extra = params
    def path(height,advance):
        return build((w,height,z,c,rate,0,1,-advance,amp,phase))
    gait = path(lift,lead)
    if rear or extra:
        other = path(lift+extra,lead+rear)
        for name in gait['joints']:
            if name.startswith(('rl_', 'rr_')):
                gait['joints'][name] = other['joints'][name]
                for f,g in zip(gait['trajectory']['frames'],other['trajectory']['frames'],strict=True):
                    f['positions'][name] = g['positions'][name]
    key = hashlib.sha256(json.dumps(params).encode()).hexdigest()[:12]
    gait.update(id='research-roll-'+key,name='Offline trial '+key)
    gait['metadata'].update(rear_lead_frames=lead+rear,rear_lift_mm=lift+extra)
    cfg = json.loads((ROOT/'configs/robot-forward120.json').read_text())
    if not compatible(gait,cfg):
        raise ValueError('outside configured joint range')
    return validate_gait(gait)


# Freeze validated parameters so later search rounds cannot change Deck choices.
PICKS = {
    'stride-trot': ('Stride trot', (76,13,255,89,1.24,4,2,.75,0,0)),
    'split-trot': ('Split trot', (79,12,249,74,1.15,6,.014,.794,-2,1)),
    'level-trot': ('Level trot', (76,11,249,76,1.15,6,1.675,.83,-2,0)),
}


def selected(slug):
    name, params = PICKS[slug]
    gait = make(params)
    gait['metadata']['trial_id'] = gait['id']
    gait.update(id='hardware-outward120-'+slug, name=name)
    return validate_gait(gait)


def candidate(rng, parent):
    p = list(parent)
    for i in rng.sample(range(len(p)),rng.randint(2,6)):
        lo,hi = BOUNDS[i]
        x = rng.gauss(p[i],(hi-lo)*.19)
        p[i] = round(min(hi,max(lo,x)),3) if i in (4,6,7) else round(min(hi,max(lo,x)))
    return p


def score(row, base):
    if row.get('bad') or row['distance'] < .75*base['distance']:
        return math.inf
    if row['track']>max(14,base['track']) or row['force']>1.25*base['force']:
        return math.inf
    return (.65*row['roll']/base['roll'] + .20*row['slip']/base['slip']
            + .1*row['drift']/.06 + .05*abs(row['yaw'])/6)


def simulate(task):
    params, seconds, mu = task
    from scripts import bare_leg_sim as sim
    from scripts.trot_replay import Replay
    row = dict(params=params,seconds=seconds,mu=mu)
    try:
        g = make(params)
        replay = Replay(g,.5)
        r = sim.run_trial(g,foot_mode='bare',scale=.5,mu=mu,duration=1.2+seconds,
                          settle=1.2,tip_dir=ROOT/'artifacts/tonight',controller=replay)
        d = r['distance_m']
        row.update(distance=d,speed=100*r['speed_m_s'],drift=abs(r['signed_drift_m'])/max(.001,d),
                   yaw=r['heading_change_deg'],roll=r['roll_max_deg']-r['roll_min_deg'],
                   tilt=r['body_tilt_peak_deg'],track=r['tracking_peak_deg'],
                   slip=r['slip_distance_m']/max(.001,d),force=max(r['normal_peak_N'].values()),
                   low=replay.low,bad=bool(replay.runtime.tracking.fault or r['fallen'] or
                   r['self_collision_time_s'] or r['unintended_ground_contact_time_s'] or d<=0))
        json.dumps(row,allow_nan=False)
    except ValueError as error:
        if isinstance(params,str):
            raise
        row = dict(params=params,seconds=seconds,mu=mu,bad=True,error=str(error))
    return row


def key(p):
    return tuple(p) if isinstance(p,list) else p


def save(path, value):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(value,encoding='utf8')
    tmp.replace(path)


def ranked(rows, seconds, surfaces):
    grouped = {}
    for (p,t,m),r in rows.items():
        if seconds==t:
            grouped.setdefault(p,{})[m]=r
    result = []
    for p,group in grouped.items():
        if isinstance(p,str) or any(m not in group or m not in grouped.get('08',{}) for m in surfaces):
            continue
        values = [score(group[m],grouped['08'][m]) for m in surfaces]
        if not math.isfinite(max(values)):
            continue
        if seconds>=30 and any(group[m][k]>grouped['08'][m][k] for k in ('roll','slip') for m in surfaces):
            continue
        result.append((.7*max(values)+.3*sum(values)/len(values),p))
    return sorted(result)


def report(rows, state):
    passed = dict((p,s) for s,p in ranked(rows,*STAGES[3]))
    finals = [(s,p) for s,p in ranked(rows,*STAGES[2]) if p in passed]
    lines = ['# Overnight straight trots', '', f'{state} at {datetime.now().astimezone().isoformat(timespec="seconds")}',
             '',f'{len(rows)} trials saved. {len(set(p for p,t,m in rows if not isinstance(p,str)))} variants evaluated.',
             '', 'Simulation only, fixed lower legs, 50% Adaptive. Smaller roll, slip and drift are better.',
             'Candidates must match or beat 08 on roll and slip for all five 30-second surfaces and both 60-second surfaces.',
             '', '| Trial | Seconds | Worst roll (deg) | Worst slip (m/m) | Worst drift (cm/m) | Min speed (cm/s) | Peak joint error (deg) |',
             '| --- | ---: | ---: | ---: | ---: | ---: | ---: |']
    for p in ['08','14']+[p for s,p in finals[:5]]:
        name = p if isinstance(p,str) else make(p)['id']
        for sec,surfaces in STAGES[2:]:
            group = [rows.get((p,sec,m)) for m in surfaces]
            if any(not r or r['bad'] for r in group):
                continue
            def worst(field):
                return max(r[field] for r in group)
            lines.append(f"| {name} | {sec} | {worst('roll'):.2f} | {worst('slip'):.3f} | {100*worst('drift'):.2f} | {min(r['speed'] for r in group):.2f} | {worst('track'):.1f} |")
        if not isinstance(p,str):
            save(OUT/(name+'.json'),json.dumps(make(p),indent=2))
    if not finals:
        lines.extend(['','No candidate has cleared every validation run yet.'])
    save(OUT/'results.md','\n'.join(lines)+'\n')


def search(end):
    rows = {}
    journal = OUT/'trials.jsonl'
    if journal.exists():
        for line in journal.read_text().splitlines():
            try:
                r=json.loads(line)
            except json.JSONDecodeError:
                continue
            rows[key(r['params']),r['seconds'],r['mu']] = r
    report(rows,'Running')
    with mp.Pool(4) as pool, journal.open('a',encoding='utf8') as log:
        print(file=log,flush=True)
        def evaluate(candidates,stage):
            sec,surfaces = STAGES[stage]
            jobs = [(p,sec,m) for p in candidates for m in surfaces if (key(p),sec,m) not in rows]
            for i in range(0,len(jobs),4):
                if time.time()>=end or (OUT/'STOP').exists():
                    return False
                for r in pool.imap_unordered(simulate,jobs[i:i+4]):
                    rows[key(r['params']),sec,r['mu']]=r
                    print(json.dumps(r,allow_nan=False),file=log,flush=True)
                report(rows,'Running')
            return True
        for stage in (0,1,2,3):
            if not evaluate(['08','14'],stage):
                return
        for cycle in count():
            if time.time()>=end or (OUT/'STOP').exists():
                break
            plan=OUT/f'round-{cycle:04}.json'
            if plan.exists():
                batch=json.loads(plan.read_text())
            else:
                rng=random.Random(193000+cycle)
                elite=[p for _,p in ranked(rows,*STAGES[1])[:8]]
                batch=[]
                seen={p for p,t,m in rows}
                while len(batch)<32:
                    parent=rng.choice(elite) if elite and rng.random()<.7 else SEED
                    p=candidate(rng,parent)
                    if tuple(p) not in seen:
                        batch.append(p)
                        seen.add(tuple(p))
                save(plan,json.dumps(batch))
            for stage,keep in enumerate((6,2,1,0)):
                if not evaluate(batch,stage):
                    report(rows,'Stopped')
                    return
                if keep:
                    allowed={tuple(p) for p in batch}
                    batch=[p for _,p in ranked(rows,*STAGES[stage]) if p in allowed][:keep]
            report(rows,f'Completed round {cycle+1}')
        report(rows,'Stopped')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--until',required=True,type=datetime.fromisoformat)
    args=parser.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'worker.lock').open('a+b') as lock:
        lock.seek(0)
        if os.name=='nt':
            import msvcrt
            msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
        else:
            import fcntl
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        search(args.until.timestamp())

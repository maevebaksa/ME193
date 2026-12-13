"""Screen 07 variations from the planted trot pose with 50 Hz target slew.

Requires the four local fixed-tip CAD meshes part_040/050/060/070.stl in
artifacts/tonight. Results are for comparison only, with no watchdog intervention.
"""
import json
import multiprocessing as mp
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from me193.leg_coordinates import planar_fk,planar_ik
from me193.shared import validate_gait

SOURCE = ROOT/'gaits/forward120/tall-trot.json'
# Relative cadence, front-to-back travel in mm, endpoint lift in mm.
GRID = [(1.,85,16)] + [(f,stroke,lift) for f in (1.12,1.24,1.36)
                        for stroke,lift in ((85,16),(90,14),(95,16),(85,12),(80,14))]


def tall_baseline():
    gait=json.loads((SOURCE.parent/'four-leg-fast.json').read_text())
    frames=gait['trajectory']['frames']
    for leg in ('fl','fr','rl','rr'):
        hip,knee=leg+'_hip',leg+'_knee'
        pts=[planar_fk(f['positions'][hip],f['positions'][knee]) for f in frames]
        xs,zs=zip(*pts)
        for f,(x,z) in zip(frames,pts):
            px=52+85*(x-min(xs))/(max(xs)-min(xs))
            pz=247-16*(max(zs)-z)/(max(zs)-min(zs))
            f['positions'][hip],f['positions'][knee]=planar_ik(px/1000,pz/1000)
        for n in (hip,knee):
            vals=[f['positions'][n] for f in frames]
            gait['joints'][n].update(offset_rad=(max(vals)+min(vals))/2,amplitude_rad=(max(vals)-min(vals))/2)
    gait['metadata'].update(source_gait_id=gait['id'],verification='Fixed-foot experimental trot, no physical validation',
        outward_mm=[52,137],stance_mm=247,lift_mm=16,entry_order=['fl','rr','fr','rl'],entry_s=1.6)
    gait.update(id='hardware-outward120-tall-trot',name='Tall trot')
    return validate_gait(gait)


def build(params):
    gait=json.loads(SOURCE.read_text())
    if params==GRID[0]:
        return gait
    factor,stroke,lift=params
    gait.update(id='hardware-outward120-quick-trot',name='Quick trot',
                frequency_hz=gait['frequency_hz']*factor)
    gait['trajectory']['period_s']=1/gait['frequency_hz']
    gait['metadata'].update(source_gait_id='hardware-outward120-tall-trot',
        outward_mm=[52,52+stroke],lift_mm=lift,frequency_multiplier=factor,
        verification='Simulation candidate only. Not validated on hardware.')
    frames=gait['trajectory']['frames']
    for leg in ('fl','fr','rl','rr'):
        hip,knee=leg+'_hip',leg+'_knee'
        for frame in frames:
            p=frame['positions']
            x,z=planar_fk(p[hip],p[knee])
            p[hip],p[knee]=planar_ik(.052+(x-.052)*stroke/85,.247+(z-.247)*lift/16)
        for name in (hip,knee):
            values=[f['positions'][name] for f in frames]
            gait['joints'][name].update(offset_rad=(max(values)+min(values))/2,
                                       amplitude_rad=(max(values)-min(values))/2)
    return validate_gait(gait)


def trial(args):
    index,scale,mu,cycles=args
    from scripts import bare_leg_sim as sim
    gait=build(GRID[index])
    result=sim.run_trial(gait,scale=scale,mu=mu,duration=1.5+cycles/(gait['frequency_hz']*scale),settle=1.5,tip_dir=ROOT/'artifacts/tonight')
    row=dict(index=index,scale=scale,mu=mu,cycles=cycles,
        cm_s=round(100*result['speed_m_s'],3),drift_cm=round(100*result['signed_drift_m'],3),
        tilt=round(result['body_tilt_peak_deg'],3),track=round(result['tracking_peak_deg'],3),
        roll=round(result['roll_max_deg']-result['roll_min_deg'],3),fallen=result['fallen'],
        contact=result['unintended_ground_contact_time_s'],collision=result['self_collision_time_s'])
    print(*row.values(),flush=True)
    return row


def shortlist(rows):
    # Match or improve baseline tilt and tracking on both surfaces.
    baseline={r['mu']:r for r in rows if r['index']==0}
    ranked=[]
    for index in range(1,len(GRID)):
        group=[r for r in rows if r['index']==index]
        if set(r['mu'] for r in group)!=set(baseline) or not group:
            continue
        if any(r['fallen'] or r['collision'] or r['contact'] or
               r['tilt']>baseline[r['mu']]['tilt'] or r['track']>baseline[r['mu']]['track'] or
               abs(r['drift_cm'])>.5 or r['cm_s']<=baseline[r['mu']]['cm_s'] for r in group):
            continue
        ranked.append((min(r['cm_s'] for r in group),index))
    return [idx for _,idx in sorted(ranked,reverse=True)]


if __name__=='__main__':
    tasks=[(i,.5,mu,3) for mu in (.8,1.2) for i in range(len(GRID))]
    with mp.Pool(4) as pool:
        rows=pool.map(trial,tasks,chunksize=1)
    (ROOT/'artifacts/trot_grid.json').write_text(json.dumps(rows,indent=2))
    print('Ranked candidates:',shortlist(rows))

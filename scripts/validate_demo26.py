"""Reproduce gait 26 model fit (--fit) or validate demo candidates at 50%.

Use python -m scripts.validate_demo26 from the simulation workspace.
The single Normal-leveling trial constrains the model but cannot identify
unique physical parameters. Validation disables leveling for every candidate.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json

from scripts.inverted_trot import np, simulate

MODELS = [(25,.35,.75,None), (25,.35,.4,None), (18,.7,.6,None), (18,.35,.75,.28)]
WIDE = dict(depth=280, center=54, shift=6, stroke=64, lift=10)
PIVOT = dict(depth=280, center=36, stroke=60, lift=10, differential=True, duty=.58)
SHAPES = {
    26: WIDE,
    32: dict(WIDE, stroke=50, lift=6, duty=.62),
    33: dict(WIDE, lift=9, duty=.62),
    34: dict(PIVOT, inside=.5),
    35: dict(PIVOT, inside=1.),
    36: dict(WIDE, center=62, shift=-2, front_lift=13, lift=8),
    37: dict(PIVOT, stroke=64, duty=.60, lift=6, inside=1.),
    38: dict(PIVOT, stroke=64, duty=.60, lift=6, inside=1., center=27),
    39: dict(WIDE, center=62, shift=-2, front_lift=16, lift=8),
    40: dict(WIDE, stroke=74, lift=13),
    41: dict(PIVOT, center=40, stroke=84, duty=.60, lift=8, inside=1.),
    42: dict(PIVOT, center=46, stroke=92, duty=.60, lift=8, inside=1.),
    43: dict(depth=280, center=48, stroke=84, duty=.60, lift=8),
    44: dict(depth=280, center=50, stroke=68, duty=.60, lift=8),
    45: dict(WIDE, stroke=72),
    46: dict(PIVOT, center=44, stroke=90, duty=.60, lift=6, inside=1.),
}


def evaluate(task):
    number, direction, model, fit, play = task
    kp, kd, mu, front = model
    series, loads = [], []
    result = simulate(**SHAPES[number], period=.6, cycles=(12 if fit else 10)/1.2,
                      play_deg=play, mu=mu, front_mu=front, gains=(kp,kd), replay=True, imu=fit,
                      turn=direction, scale=.5, filtered=series if fit else None,
                      trace=None if fit else series, load_trace=loads, save=False)
    # Exclude the first and last seconds. Use the synthetic IMU for fitting
    # and the physical body frame for the leveling-off simulation comparisons.
    _, roll, pitch, rate = np.array(series)[100:-100].T
    row = dict(play_deg=play, gait=number, turn=direction, model=model, leveling=fit,
               peak_tilt=result['peak_tilt'], cm_s=result['cm_s'],
               drift_cm=result['drift_cm'], yaw_deg=result.get('yaw_deg'),
               roll_std_deg=float(roll.std()))
    if not direction:
        t, phase, fr, fl = np.array(loads).T
        for leg, ph, force in [('fr',phase,fr), ('fl',(phase+.5)%1,fl)]:
            mid = (t>1) & (ph>.64) & (ph<.86)
            row[leg+'_mid_swing_loaded_fraction'] = float((force[mid]>1).mean()) if mid.any() else None
    if fit and np.isfinite(roll).all():
        spectrum = np.fft.rfft((roll-roll.mean())*np.hanning(len(roll)),10000)
        hz = np.argmax(abs(spectrum))*.01
        observed = [4.135,19.78,1.833,24.81,.80]
        metrics = np.array([roll.std(),np.ptp(roll),pitch.std(),np.mean(rate**2)**.5,hz])
        row.update(metrics=metrics.tolist(), loss=float(np.linalg.norm(metrics/observed-1)))
    return row


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fit', action='store_true')
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--play-deg', type=float, default=0.)
    args = parser.parse_args()
    if args.fit:
        grid = product([14,18,25,34],[.35,.7],[.4,.75],[None,.28])
        tasks = [(26,None,model,True) for model in grid]
    else:
        tasks = [(n,d,m,False) for n in SHAPES
                 for d in (['left','right'] if SHAPES[n].get('differential') else [None]) for m in MODELS]
    with ProcessPoolExecutor(args.workers) as pool:
        for row in pool.map(evaluate, [(*task,args.play_deg) for task in tasks]):
            print(json.dumps(row,allow_nan=False),flush=True)

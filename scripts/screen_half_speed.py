"""Compare 26/45 forward and 41/46 left over 7.2 seconds at 50%."""
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json

from scripts.validate_demo26 import MODELS, SHAPES, simulate


def run(task):
    number, model = task
    kp, kd, mu, front = MODELS[model]
    shape = SHAPES[number]
    turn = 'left' if shape.get('differential') else None
    result = simulate(**shape, period=.6, cycles=6, turn=turn, replay=True,
                      scale=.5, play_deg=2.6, gains=(kp,kd), mu=mu, front_mu=front, save=False)
    return dict(gait=number, model=model, turn=turn,
                **{k: round(float(result[k]), 2)
                   for k in ('cm_s','yaw_deg','drift_cm','peak_tilt') if k in result})


if __name__ == '__main__':
    with ProcessPoolExecutor(4) as pool:
        for row in pool.map(run, product([26,45,41,46], range(len(MODELS)))):
            print(json.dumps(row), flush=True)

"""Offline COM/support optimizer. Never changes deployed gaits or commands hardware."""
import argparse
import copy
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT/'.sim-deps'))
import mujoco
import numpy as np
from me193.leg_coordinates import planar_fk, planar_ik, outward_sign
from me193.shared import sample_gait, validate_gait
from scripts.paired_stop_sim import to_cad, wrap, run_trial

LEGS = ('fl', 'fr', 'rl', 'rr')
OUT = ROOT/'artifacts/walking_balance_audit'


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def corrected_pose(source, phase, parameters):
    q = sample_gait(source, phase/source['frequency_hz'])
    # Both front swings peak at .4 and .9. A common robot-forward foot
    # translation moves the supported body rearward; no left/right trim.
    shift = float(parameters[0]+parameters[1]*(1+math.cos(4*math.pi*(phase-.4)))/2)
    for leg in LEGS:
        x, down = planar_fk(q[leg+'_hip'], q[leg+'_knee'])
        h, k = planar_ik(x+outward_sign(leg)*shift, down)
        if not -2*math.pi/3 <= h <= 2*math.pi/3 or not 0 <= k <= 2*math.pi/3:
            raise ValueError('Electrical range exceeded')
        q[leg+'_hip'], q[leg+'_knee'] = h, k
    return q


class SupportAudit:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(ROOT/'models/cad_mass_v5/robot.xml'))
        self.data = mujoco.MjData(self.model)
        self.profile = json.loads((ROOT/'models/cad_mass_v5/profile.json').read_text())
        self.meshes = {}
        for leg in LEGS:
            gid = self.model.geom(leg+'_foot').id
            mesh = self.model.geom_dataid[gid]
            start, count = self.model.mesh_vertadr[mesh], self.model.mesh_vertnum[mesh]
            self.meshes[leg] = gid, self.model.mesh_vert[start:start+count].copy()

    @staticmethod
    def margin(points, com):
        points = sorted(set(map(tuple, points)))
        def cross(a, b, c):
            return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        def half(sequence):
            hull = []
            for point in sequence:
                while len(hull) > 1 and cross(hull[-2], hull[-1], point) <= 0:
                    hull.pop()
                hull.append(point)
            return hull
        hull = np.array(half(points)[:-1]+half(points[::-1])[:-1])
        return min(float(((b-a)[0]*(com-a)[1]-(b-a)[1]*(com-a)[0])/np.linalg.norm(b-a))
                   for a, b in zip(hull, np.roll(hull, -1, axis=0)))

    def pose(self, q, stance):
        m, d = self.model, self.data
        cad = to_cad(self.profile, q)
        for n, v in cad.items():
            jid = m.joint(n).id
            if m.jnt_limited[jid] and not m.jnt_range[jid, 0]-1e-8 <= v <= m.jnt_range[jid, 1]+1e-8:
                raise ValueError('CAD joint limit exceeded: '+n)
            d.qpos[m.jnt_qposadr[jid]] = v
        for leg in LEGS:
            jid = m.joint(leg+'_foot_pin').id
            pin = wrap(-cad[leg+'_hip']-cad[leg+'_knee'])
            if not m.jnt_range[jid, 0] <= pin <= m.jnt_range[jid, 1]:
                raise ValueError('Level sole outside original stop range')
            d.qpos[m.jnt_qposadr[jid]] = pin
        mujoco.mj_forward(m, d)
        com = d.subtree_com[m.body('base').id, :2]
        soles, pins = [], []
        for leg in stance:
            gid, vertices = self.meshes[leg]
            world = vertices@d.geom_xmat[gid].reshape(3, 3).T+d.geom_xpos[gid]
            # Actual CAD mesh sole vertices; ideal level/fully contacted soles.
            soles.extend(world[world[:, 2] <= world[:, 2].min()+.002, :2])
            pins.append(d.site(leg+'_toe').xpos[:2].copy())
        return dict(com_xy_m=com.tolist(), sole_margin_m=self.margin(soles, com),
                    pin_margin_m=self.margin(pins, com))

    def evaluate(self, source, parameters=(0., 0.), count=64):
        # Detect planned swing from original path, independent of translation.
        phases = np.arange(count)/count
        poses = [sample_gait(source, float(p)/source['frequency_hz']) for p in phases]
        down = np.array([[planar_fk(q[l+'_hip'], q[l+'_knee'])[1] for l in LEGS] for q in poses])
        maximum = down.max(axis=0)
        rows = []
        for phase, depths in zip(phases, down):
            swing = [l for l, depth, maximum_depth in zip(LEGS, depths, maximum) if maximum_depth-depth > .003]
            if len(swing) != 1:
                continue
            stance = [l for l in LEGS if l not in swing]
            row = self.pose(corrected_pose(source, float(phase), parameters), stance)
            rows.append(dict(phase=float(phase), swing=swing[0], **row))
        if not rows:
            raise ValueError('No single-foot swings identified')
        return dict(min_sole_margin_m=min(r['sole_margin_m'] for r in rows),
                    min_pin_margin_m=min(r['pin_margin_m'] for r in rows), rows=rows)


def build(source, parameters):
    gait = copy.deepcopy(source)
    gait['id'] = 'research-supported-crawl'
    gait['name'] = 'Research COM-supported crawl - NOT hardware validated'
    gait['trajectory']['frames'] = [dict(phase=i/256, positions=corrected_pose(source, i/256, parameters)) for i in range(256)]
    for name in gait['joints']:
        values = [f['positions'][name] for f in gait['trajectory']['frames']]
        low, high = min(values), max(values)
        gait['joints'][name] = dict(offset_rad=(low+high)/2, amplitude_rad=(high-low)/2, phase_rad=0.)
    peak = max(abs(gait['trajectory']['frames'][(i+1)%256]['positions'][n]-f['positions'][n])*256*gait['frequency_hz']
               for i, f in enumerate(gait['trajectory']['frames']) for n in gait['joints'])
    if peak > 5.:
        raise ValueError('Target slew exceeds runtime ceiling')
    gait['metadata'].update(hardware_validated=False, support_translation_m=list(parameters),
                            max_target_joint_rate_rad_s=peak,
                            verification='Offline candidate; static support assumes sole-flat stance contact. Dynamic metrics in walking_balance_audit; never deployed.')
    return validate_gait(gait)



def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--simulate', action='store_true')
    parser.add_argument('--iterations', type=int, default=8)
    parser.add_argument('--duration', type=float, default=30.)
    parser.add_argument('--timestep', type=float, default=.0005)
    args = parser.parse_args()
    audit = SupportAudit()
    sources = {n: json.loads((ROOT/f'gaits/forward120/{n}.json').read_text()) for n in ('manual-baseline', 'recovered-crawl')}
    for name, source in sources.items():
        write(OUT/f'{name}_static.json', audit.evaluate(source, count=256))
    source = sources['recovered-crawl']; history = []
    def objective(parameters):
        try:
            result = audit.evaluate(source, parameters)
            # Require pin margin too: do not rely on toe/heel-edge support.
            penalty = max(0., .005-result['min_pin_margin_m'])*1000
            score = penalty+sum(float(p*p) for p in parameters)*10
            history.append(dict(parameters=list(parameters), score=score,
                                sole_margin_m=result['min_sole_margin_m'], pin_margin_m=result['min_pin_margin_m']))
            return score
        except ValueError:
            return 1e4
    # Differential evolution (DE/rand/1/bin), deterministic and dependency-light.
    rng = np.random.default_rng(193)
    lower, upper = np.array([-.02, 0.]), np.array([.07, .09])
    population = rng.uniform(lower, upper, size=(12, 2))
    scores = np.array([objective(p) for p in population])
    for iteration in range(args.iterations):
        for index in range(len(population)):
            choices = [i for i in range(len(population)) if i != index]
            a, b, c = population[rng.choice(choices, 3, replace=False)]
            mutant = np.clip(a+.7*(b-c), lower, upper)
            mask = rng.random(2)<.8; mask[rng.integers(2)] = True
            trial = np.where(mask, mutant, population[index]); score = objective(trial)
            if score <= scores[index]:
                population[index], scores[index] = trial, score
    parameters = population[np.argmin(scores)]
    candidate = build(source, parameters)
    write(OUT/'candidate.json', candidate)
    support = audit.evaluate(candidate, count=256)
    write(OUT/'candidate_static.json', support)
    write(OUT/'optimization.json', dict(method='seeded differential evolution', seed=193,
        parameters=parameters.tolist(), evaluations=history,
        limits='Estimated CAD mass; level sole contact assumed. Static support cannot certify passive foot grip, tracking, torque reserve or real balance.'))
    print(json.dumps(dict(parameters=parameters.tolist(), static_pin_margin_m=support['min_pin_margin_m'],
                          static_sole_margin_m=support['min_sole_margin_m'])), flush=True)
    if args.simulate:
        for name, gait in [('recovered_baseline', source), ('supported_candidate', candidate)]:
            print('Dynamic original-stops trial: '+name, flush=True)
            try:
                metrics = run_trial(gait, duration=args.duration, scale=.25, foot_variant={},
                                    mu_high=1.8, timestep=args.timestep, record_dir=OUT/name)
                print(json.dumps(dict(name=name, metrics={k: metrics[k] for k in (
                    'speed_m_s', 'drift_m', 'fallen', 'body_tilt_peak_deg', 'loaded_tilt_peak_deg',
                    'tracking_peak_deg', 'torque_utilization_peak')})), flush=True)
            except Exception as exc:
                write(OUT/name/'failure.json', dict(error=str(exc), type=type(exc).__name__))
                print(name+': '+str(exc), flush=True)


if __name__ == '__main__':
    main()

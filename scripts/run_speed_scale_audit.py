"""Isolated signed-roll/speed study. No hardware and no deployed gait edits."""
import csv
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT/'.sim-deps'))
from me193.shared import sample_gait
from me193.leg_coordinates import planar_fk


def instrumented_trial():
    """Reuse exact physics runner; add signed body roll only to its trace."""
    path = ROOT/'scripts/paired_stop_sim.py'
    source = path.read_text()
    old = 'rows.append([float(data.time),*data.subtree_com[base],bodytilt,tracking,util,'
    new = 'rows.append([float(data.time),*data.subtree_com[base],bodytilt,tracking,util,math.degrees(math.atan2(data.xmat[base,7],data.xmat[base,8])), '
    header = "'tracking_peak_deg','torque_utilization']+[l+"
    assert source.count(old) == 1 and source.count(header) == 1
    source = source.replace(old, new).replace(header, "'tracking_peak_deg','torque_utilization','signed_roll_deg']+[l+")
    namespace = dict(__name__='isolated_speed_scale_runner', __file__=str(path))
    exec(compile(source, str(path), 'exec'), namespace)
    return namespace['run_trial']


def summarize(path, gait, scale):
    rows = list(csv.DictReader((path/'trace.csv').open()))
    measured = [r for r in rows if float(r['time_s']) >= 3.]
    cycles = {leg: [] for leg in ('fl', 'fr', 'rl', 'rr')}
    maximum = {leg: max(planar_fk(f['positions'][leg+'_hip'], f['positions'][leg+'_knee'])[1]
                       for f in gait['trajectory']['frames']) for leg in cycles}
    for row in measured:
        q = sample_gait(gait, max(0., float(row['time_s'])-3.)*scale)
        for leg in cycles:
            depth = planar_fk(q[leg+'_hip'], q[leg+'_knee'])[1]
            if maximum[leg]-depth > .003:
                cycles[leg].append(row)
    result = dict(roll_convention='Negative body roll means robot left side (+Y) down; COM drift is translation, not lean.',
                  signed_com_y_displacement_m=float(measured[-1]['com_y'])-float(measured[0]['com_y']),
                  body_roll_min_deg=min(float(r['signed_roll_deg']) for r in measured),
                  body_roll_max_deg=max(float(r['signed_roll_deg']) for r in measured), per_swing={})
    for leg, selected in cycles.items():
        result['per_swing'][leg] = dict(samples=len(selected),
            min_roll_deg=min(float(r['signed_roll_deg']) for r in selected),
            max_roll_deg=max(float(r['signed_roll_deg']) for r in selected),
            min_swing_normal_N=min(float(r[leg+'_normal_N']) for r in selected),
            min_other_contact_count=min(sum(float(r[l+'_normal_N'])>.1 for l in cycles if l!=leg) for r in selected),
            other_unloaded_fraction={l:sum(float(r[l+'_normal_N'])<=.1 for r in selected)/len(selected) for l in cycles if l!=leg})
    (path/'signed_roll_summary.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


def main():
    path = ROOT/'gaits/forward120/supported-crawl.json'
    if not path.exists():
        path = ROOT/'artifacts/walking_balance_audit/candidate.json'
    gait = json.loads(path.read_text()); out = ROOT/'artifacts/speed_scale_audit'
    out.mkdir(parents=True, exist_ok=True)
    (out/'gait.json').write_text(json.dumps(gait, indent=2)+'\n')
    trial = instrumented_trial(); results = {}
    for label, scale in [('scale025', .25), ('scale100', 1.)]:
        print(label, flush=True)
        metrics = trial(gait, duration=3+2/(gait['frequency_hz']*scale), scale=scale,
                        foot_variant={}, mu_high=1.8, timestep=.0005, record_dir=out/label)
        roll = summarize(out/label, gait, scale)
        results[label] = dict(metrics=metrics, signed_roll=roll)
        (out/'comparison.json').write_text(json.dumps(results, indent=2)+'\n')
        print(json.dumps(dict(label=label, metrics={k:metrics[k] for k in ('speed_m_s', 'tracking_peak_deg',
              'torque_utilization_peak', 'body_tilt_peak_deg', 'loaded_tilt_peak_deg', 'fallen')}, signed_roll=roll)), flush=True)


if __name__ == '__main__':
    main()

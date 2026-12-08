"""Read-only summary of the left motor-reserve search and recorded holdouts."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'artifacts/cad_motor_reserve_v1'


def main():
    study = BASE / 'turns/left_local_v1'
    completed = json.loads((study / 'complete.json').read_text())
    manifest = json.loads((study / 'manifest.json').read_text())
    lines = ['# Left-turn motor-reserve study', '',
             'Research simulation only. The frozen nominal v5 model uses the estimated 6 V motor curve. '
             'Post-settle demand reserve is not a measured servo load factor, current limit, or thermal rating.', '',
             f"Three seed screens preceded {completed['physics_evaluations']} local optimizer physics calls: "
             'CEM, hill climbing and random search, four calls each, one common seed and warm observation. '
             'This small local comparison has no across-seed error bars. Warm reuse and long holdouts are excluded from its optimizer budget.', '',
             'All optimizer trials last 25 seconds, including 5 seconds settling. The objective rewards signed yaw rate '
             'and penalizes COM excursion; the selected candidate need not have the single largest raw yaw rate.', '',
             '| Method | Proposal | Valid short trial | Yaw (deg/s) | Max COM excursion (m) | Peak utilization |',
             '|---|---:|---|---:|---:|---:|']
    for path in sorted(study.glob('*/proposal_*.json')):
        r = json.loads(path.read_text())
        if r['invalid_ik']:
            continue
        lines.append(f"| {r['method']} | {r['proposal_index']} | {r['valid']} | "
                     f"{r['signed_yaw_rate_deg_s']:.6f} | {r['metrics']['stability']['max_com_excursion_m']:.6f} | "
                     f"{r['reserve']['peak_utilization']:.6f} |")
    lines += ['', '## Separate 60-second holdouts', '',
              '| Candidate | All gates pass | Signed yaw (deg/s) | Excursion (m) | Peak utilization | RMS / peak tracking (deg) |',
              '|---|---|---:|---:|---:|---:|']
    for name in ('left_seed00_60s', 'left_local_best_60s'):
        folder = BASE / 'holdouts' / name
        if not (folder / 'qualification.json').exists():
            lines.append(f'| {name} | Pending | — | — | — | — |')
            continue
        q = json.loads((folder / 'qualification.json').read_text())
        m = json.loads((folder / 'metrics.json').read_text())
        motor = m['stability']['motor_reserve']
        lines.append(f"| {name} | {q['nominal_qualified']} | "
                     f"{q['assessment']['signed_yaw_rate_deg_s']:.6f} | {m['stability']['max_com_excursion_m']:.6f} | "
                     f"{motor['peak_utilization']:.6f} | {motor['rms_tracking_deg']:.4f} / {motor['peak_tracking_deg']:.4f} |")
    lines += ['', 'Required post-settle limits: utilization ≤0.8, joint RMS tracking ≤3°, peak tracking ≤6°, '
              'plus all foot-lift, direction, contact, joint-margin and orientation gates. Startup is reported separately and is not qualified. '
              'Short trials allow at most 0.06 m excursion; the frozen 60-second validator allows 0.15 m. '
              'No hardware transfer or exact CAD motion audit is claimed here.', '',
              'The manifest and sources directory preserve the exact model, generator, observer, bounds, and method inputs. '
              'No physics or model limits were changed during this search.', '']
    (study / 'REPORT.md').write_text('\n'.join(lines), encoding='utf-8')


if __name__ == '__main__':
    main()

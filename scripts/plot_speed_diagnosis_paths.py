"""Render existing read-only gait diagnosis; does not rerun physics."""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'artifacts/cad_speed_diagnosis/kinematic_slip'


def main():
    reports = json.loads((OUT / 'summary.json').read_text())['cases']
    fig, axes = plt.subplots(3, 2, figsize=(13, 12))
    lines = ['# Measured speed-loss diagnostics', '', 'HISTORICAL V3 ONLY: later CAD checks found knee interference. These are earlier-simulator diagnostics, not mechanically clearance-qualified performance. Use separately verified v4 results for the assignment.', '',
             'These three exact replays are diagnostic comparisons, not optimizer evaluations. All source speed, displacement, heading and work values reproduce exactly. The 24-second large-step case is a screening result, not a long-verification claim.', '',
             '| Case | Total / settle (s) | COM (cm/s) | Nominal stroke × frequency / duty (cm/s) | Loaded foot slip range (cm/s) | Pin tracking RMS range (mm) |',
             '|---|---:|---:|---:|---:|---:|']
    for i, r in enumerate(reports):
        slip = [100*f['mean_loaded_contact_slip_speed_m_s'] for f in r['foot_kinematics'].values()]
        error = [f['rms_pin_tracking_error_mm'] for f in r['foot_kinematics'].values()]
        m = r['reference_metrics']
        lines.append(f"| {r['label']} | {m['duration_s']} / {m['settle_s']} | {100*r['actual_com_speed_m_s']:.4f} | {100*r['nominal_no_slip_stance_speed_m_s']:.4f} | {min(slip):.2f}–{max(slip):.2f} | {min(error):.2f}–{max(error):.2f} |")
        period = 1/r['frequency_hz']
        for leg in ('fl', 'fr', 'rl', 'rr'):
            with (OUT/r['label']/f'{leg}_pin_contact.csv').open() as handle:
                rows = list(csv.DictReader(handle))
            def col(name): return np.array([float(row[name]) for row in rows])
            t = col('time_s')
            keep = (t >= m['settle_s']+2*period) & (t < m['settle_s']+4*period)
            x = col('actual_world_pin_x_m')[keep]
            z = col('actual_world_pin_z_m')[keep]
            axes[i, 0].plot(x-x[0], z, label=leg.upper())
        # Body-frame comparison separates robot translation from joint tracking.
        with (OUT/r['label']/'rl_pin_contact.csv').open() as handle:
            rows = list(csv.DictReader(handle))
        for prefix, label, style in [('command_body_pin_', 'Commanded BL pin', '--'), ('actual_body_pin_', 'Actual BL pin', '-')]:
            x = np.array([float(row[prefix+'x_m']) for row in rows])[keep]
            z = np.array([float(row[prefix+'z_m']) for row in rows])[keep]
            axes[i, 1].plot(x, z, style, label=label)
        axes[i, 0].set(title=f"{r['label']}: actual world pin paths, cycles 3–4", xlabel='World x change from each pin start (m)', ylabel='World pin height (m)')
        axes[i, 1].set(title=f"{r['label']}: BL pin in body frame", xlabel='Body x (m)', ylabel='Body z (m)')
        for ax in axes[i]:
            ax.legend(fontsize=8); ax.grid(alpha=.2)
    fig.suptitle('Measured FK pin motion: pin travel is not sole clearance or contact slip')
    fig.tight_layout(); fig.savefig(OUT/'pin_trajectories.png', dpi=180); plt.close(fig)
    lines += ['',
        'The gentle gait requests only 1.475 cm/s nominal stance travel. Larger stride and higher frequency raise that command to 9.253 cm/s, and measured progress rises from 0.622 to 7.113 cm/s with unchanged nominal 6 V motor physics. This is evidence that the previous search range was too conservative, not evidence that more motor torque is required.', '',
        'The gentle gait never hits the target-rate limiter. The large-step case differs from its limited target on roughly 2% of front-knee steps; the crawl is limited more often. Raising a cap alone therefore cannot explain the gentle gait’s low speed.', '',
        'The faster lifting case still has tracking error, rear-knee torque saturation and contact slip. Their percentages are descriptive, not estimates of recoverable speed. Consult the separate actuator-sensitivity ablations before assigning causality to torque or gain changes.', '',
        'Slip is the force-weighted tangential speed of foot material at actual ground contact points, from point Jacobians, sampled at 100 Hz. These speeds can exceed robot speed when a loaded foot scrubs back and forth. Integrated slip distances in diagnosis.json must not be compared directly across unequal trial durations; the table uses loaded-time averages.', '',
        'FK pin positions agree with MuJoCo pin sites within 9.1e-13 m. The pin trajectory figure covers two complete cycles after two warm-up cycles. Each world trace has its own initial x subtracted; world height is absolute. The pin is above the passive sole, so pin height does not certify foot lift. Actual sole-mesh clearance and unloading qualification are separate metrics.', '',
        'Waveform lag in diagnosis.json is correlation lag over ±0.5 seconds, not an isolated servo response delay. Model friction remains 0.8 on all feet. These simulations do not establish hardware performance.']
    (OUT/'MEASURED_FINDINGS.md').write_text('\n'.join(lines)+'\n', encoding='utf-8')


if __name__ == '__main__': main()

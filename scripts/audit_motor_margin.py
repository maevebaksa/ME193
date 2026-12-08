"""Observe existing gait physics without changing its motor limits or control.

Raw PD demand is a controller diagnostic, not inverse-dynamics required torque.
The speed envelope is an estimate, not measured LX16A dynamometer data.
"""
import json
import hashlib
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from me193.sim.runner import run_trial


class MarginObserver:
    def __init__(self, settle=5):
        self.settle = settle
        self.rows = []

    def step(self, model, data):
        if data.time < self.settle:
            return
        # Runner calls mj_forward immediately before this observer. Unit-gear
        # position actuators have length=q and velocity=qdot here.
        ctrl = np.clip(data.ctrl, model.actuator_ctrlrange[:, 0], model.actuator_ctrlrange[:, 1])
        raw = model.actuator_gainprm[:, 0] * ctrl + model.actuator_biasprm[:, 0] + model.actuator_biasprm[:, 1] * data.actuator_length + model.actuator_biasprm[:, 2] * data.actuator_velocity
        envelope = 1.4709975 * np.maximum(0, 1 - abs(data.actuator_velocity) / 5.8177642)
        self.rows.append(np.stack((raw, data.actuator_force.copy(), envelope,
                                  ctrl - data.actuator_length, data.actuator_velocity.copy(),
                                  model.actuator_forcerange[:, 1].copy())))
        self.names = [model.actuator(i).name for i in range(model.nu)]

    def finish(self):
        values = np.array(self.rows)
        result = {}
        for i, name in enumerate(self.names):
            raw, actual, available, error, velocity, enforced = values[:, :, i].T
            result[name] = dict(
                peak_applied_Nm=float(max(abs(actual))),
                peak_raw_PD_Nm=float(max(abs(raw))),
                stall_over_peak_applied=float(1.4709975 / max(abs(actual))),
                demand_exceeds_current_speed_envelope_pct=float(100*np.mean(abs(raw)>available+1e-8)),
                demand_exceeds_enforced_limit_pct=float(100*np.mean(abs(raw)>enforced+1e-8)),
                tracking_error_rms_deg=float(np.rad2deg(np.sqrt(np.mean(error**2)))),
                tracking_error_peak_deg=float(np.rad2deg(max(abs(error)))),
                peak_actual_speed_rad_s=float(max(abs(velocity))),
                near_stall_applied_pct=float(100*np.mean(abs(actual)>=.9*1.4709975)),
            )
        return dict(samples=len(values), joints=result)


def main():
    out = ROOT/'artifacts/motor_margin_v5'
    if out.exists():
        raise ValueError('Preserve existing audit; output already exists')
    out.mkdir()
    paths = {
        'left': 'Milestone 10/mass_and_turns_v5/turns/left/nominal60',
        'right': 'Milestone 10/mass_and_turns_v5/turns/right/nominal60',
        'forward_fast': 'artifacts/cad_turn_v2/baselines/forward_fast_60s',
        'forward_straight': 'artifacts/cad_turn_v2/baselines/forward_straight_60s',
    }
    result = dict(note='500 Hz post-step/post-forward diagnostic. Raw PD demand is not inverse-dynamics required torque. Actual force is clipped; its ratio to stall is not a validated safety factor. Enforced envelope uses preceding-step speed; current-speed envelope is reported separately. No thermal or hardware validation.', trials={})
    for name, relative in paths.items():
        p = ROOT/relative
        old = json.loads((p/'metrics.json').read_text())
        gait = json.loads((p/'gait.json').read_text())
        observer = MarginObserver()
        metrics = run_trial(gait, ROOT/'models/cad_mass_v5/robot.xml', duration=60, settle=5,
                            paddle_slew_rad_s=5, initial_sole_clearance_m=.003,
                            control_interval_s=.02, observer=observer)
        comparison = {k:dict(original=old.get(k), replay=metrics.get(k)) for k in
                      ('speed_cm_s','yaw_rate_deg_s','fallen','maximum_heading_error_deg')}
        result['trials'][name] = dict(source=relative, comparison=comparison, diagnostics=metrics['stability'])
        (out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
        print(name, json.dumps(comparison), flush=True)
    sources = [Path(__file__), ROOT/'me193/sim/runner.py', ROOT/'models/cad_mass_v5/robot.xml', ROOT/'models/cad_mass_v5/profile.json']
    sources += [ROOT/p/f for p in paths.values() for f in ('gait.json','metrics.json')]
    result['source_sha256'] = {p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')


if __name__ == '__main__':
    main()

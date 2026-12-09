"""Dependency-light packaging of a gated offline crawl candidate; no hardware access."""
import json
from pathlib import Path
from me193.shared import validate_gait

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/"artifacts/walking_balance_audit"


def build_controller_gait():
    """Package only after fine-step simulation gates pass; never installs it."""
    gait = json.loads((OUT/'candidate.json').read_text())
    metrics = json.loads((OUT/'supported_candidate_fine/metrics.json').read_text())
    if (metrics['fallen'] or metrics['torque_utilization_peak'] >= .85
            or metrics['tracking_peak_deg'] >= 10
            or metrics['hard_stop']['max_overtravel_deg'] > .1
            or metrics['body_tilt_peak_deg'] >= 20
            or metrics['loaded_tilt_peak_deg'] >= 20):
        raise ValueError('Candidate has not passed the fine-step simulation gates')
    gait['id'] = 'hardware-outward120-supported-crawl'
    gait['name'] = 'Balance-transfer crawl (TEST)'
    for frame in gait['trajectory']['frames']:
        frame['positions'] = {n: round(v, 5) for n, v in frame['positions'].items()}
    for name in gait['joints']:
        values = [f['positions'][name] for f in gait['trajectory']['frames']]
        low, high = min(values), max(values)
        gait['joints'][name] = dict(offset_rad=(low+high)/2, amplitude_rad=(high-low)/2, phase_rad=0.)
    gait['metadata'].update(hardware_validated=False, packaging_angle_quantization_rad=.00001,
        source_candidate='walking_balance_audit/candidate.json', tested_speed_scale=.25,
        fine_step_simulation={k: metrics[k] for k in (
            'speed_m_s', 'drift_m', 'body_tilt_peak_deg', 'loaded_tilt_peak_deg',
            'tracking_peak_deg', 'torque_utilization_peak', 'complete_cycles', 'fallen')},
        fine_step_max_stop_overtravel_deg=metrics['hard_stop']['max_overtravel_deg'],
        verification='TEST ONLY: two-cycle nominal simulation at 25% speed with original CAD stops and assumed friction 1.8. Improved nominal support/tilt, not hardware validated; lateral drift can worsen. No measured pad latch, startup-from-Stand, thermal or robustness validation. No left/right joint trim.')
    return validate_gait(gait)


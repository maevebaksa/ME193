"""Unidentified timed-servo command hypotheses; never a hardware calibration."""
import math
import numpy as np
from .motor_reserve import ReserveObserver


class TimedReference:
    def __init__(self, initial, mode='previous_reference'):
        if mode not in ('previous_reference', 'measured_angle'):
            raise ValueError('Unknown timed reference hypothesis')
        self.mode = mode
        initial = np.asarray(initial, dtype=float)
        if initial.ndim != 1 or not len(initial) or not np.isfinite(initial).all():
            raise ValueError('Initial reference must be a finite vector')
        self.start = self.endpoint = initial.copy()
        self.started = 0.
        self.duration = 1.
        self.slope = np.zeros_like(self.start)

    def value(self, time):
        fraction = np.clip((time-self.started)/self.duration, 0., 1.)
        return self.start + fraction*(self.endpoint-self.start)

    def command(self, endpoint, time, duration, measured):
        endpoint = np.asarray(endpoint, dtype=float)
        measured = np.asarray(measured, dtype=float)
        if duration <= 0 or not math.isfinite(duration) or not math.isfinite(time):
            raise ValueError('Invalid timed command timing')
        if endpoint.shape != self.start.shape or measured.shape != self.start.shape or not np.isfinite(endpoint).all() or not np.isfinite(measured).all():
            raise ValueError('Invalid timed command angles')
        start = self.value(time) if self.mode == 'previous_reference' else measured.copy()
        self.start, self.endpoint = start.copy(), endpoint.copy()
        self.started, self.duration = time, duration
        self.slope = (self.endpoint-self.start)/duration


class TimedReserveObserver(ReserveObserver):
    """Same reserve gates with explicit ramp velocity and reference-aligned error."""
    def set_timed_reference(self, endpoint, slope, mode):
        endpoint, slope = np.asarray(endpoint), np.asarray(slope)
        if mode not in ('previous_reference', 'measured_angle') or endpoint.shape != (10,) or slope.shape != (10,) or not np.isfinite(endpoint).all() or not np.isfinite(slope).all():
            raise ValueError('Timed observer requires finite ten-actuator vectors and a known hypothesis')
        self.endpoint = endpoint.copy()
        self.ramp_speed = slope.copy()
        self.reference_mode = mode

    def step(self, model, data):
        # Let the frozen observer retain its finite/model/contiguity checks and
        # support bookkeeping. Replace only its requested-speed estimate with
        # the externally specified command ramp, then recompute the row/gates.
        before = len(self.rows)
        super().step(model, data)
        if not hasattr(self, 'endpoint'):
            raise ValueError('Timed observer requires explicit command reference')
        if not np.isfinite(self.ramp_speed).all() or not np.isfinite(self.endpoint).all():
            raise ValueError('Nonfinite timed reference')
        ctrl = np.clip(data.ctrl, model.actuator_ctrlrange[:,0], model.actuator_ctrlrange[:,1])
        velocity = data.actuator_velocity.copy()
        raw = model.actuator_gainprm[:,0]*ctrl + model.actuator_biasprm[:,0] + model.actuator_biasprm[:,1]*data.actuator_length + model.actuator_biasprm[:,2]*velocity
        available = self.stall*np.maximum(0, 1-np.maximum(abs(velocity), abs(self.ramp_speed))/self.no_load)
        utilization = abs(raw)/np.maximum(available, 1e-12)
        if len(self.rows) > before:
            self.rows[-1][2] = available
            self.rows[-1][5] = self.ramp_speed
            self.rows[-1][6] = utilization
            if not hasattr(self, 'endpoint_errors'):
                self.endpoint_errors = []
            self.endpoint_errors.append(self.endpoint-data.actuator_length)
        else:
            # Separate correct ramp startup maximum; inherited startup estimate
            # is replaced at finish, not used as a qualification gate.
            self.timed_startup_peak = max(getattr(self, 'timed_startup_peak', 0.), float(max(utilization)))

    def finish(self):
        result = super().finish()
        reserve = result['motor_reserve']
        errors = np.asarray(self.endpoint_errors)
        reserve['endpoint_rms_tracking_deg'] = float(np.rad2deg(np.sqrt(np.mean(errors**2, axis=0))).max())
        reserve['endpoint_peak_tracking_deg'] = float(np.rad2deg(abs(errors)).max())
        reserve['reference_mode'] = self.reference_mode
        reserve['tracking_reference'] = 'Timed internal-reference hypothesis, sampled at each physics-step endpoint'
        reserve['startup_peak_utilization'] = getattr(self, 'timed_startup_peak', 0.)
        reserve['assumption'] = 'Unidentified timed-command hypothesis; unchanged PD gains and 6 V envelope. Aligned error controls tracking gates; endpoint error is reported separately. Not measured firmware behavior.'
        for index, name in enumerate(self.names):
            reserve['joints'][name]['endpoint_rms_tracking_deg'] = float(np.rad2deg(np.sqrt(np.mean(errors[:, index]**2))))
            reserve['joints'][name]['endpoint_peak_tracking_deg'] = float(np.rad2deg(abs(errors[:, index])).max())
        return result

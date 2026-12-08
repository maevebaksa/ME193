"""Read-only research qualification against an estimated 6 V servo envelope.

Reserve is relative to unclipped model PD effort, not measured load or thermal
capability. Requested speed is the average slew-limited target change per
control interval, never a derivative of the held target at physics frequency.
"""
import math
import numpy as np
from .stability import StabilityObserver

LIMITS = dict(max_utilization=0.8, rms_tracking_deg=3.0, peak_tracking_deg=6.0)


class ReserveObserver:
    def __init__(self, settle_s=5., control_interval_s=.02, stall_nm=1.4709975,
                 no_load_rad_s=5.8177642, record_path=None):
        self.settle = float(settle_s)
        self.control_dt = float(control_interval_s)
        self.stall = float(stall_nm)
        self.no_load = float(no_load_rad_s)
        if not all(math.isfinite(x) for x in (self.settle,self.control_dt,self.stall,self.no_load)) or self.settle<0 or min(self.control_dt,self.stall,self.no_load)<=0:
            raise ValueError('Invalid reserve observer parameters')
        self.support = StabilityObserver(settle_s, record_path=record_path)
        self.last_tick = None
        self.last_ctrl = None
        self.previous_time = None
        self.rows = []
        self.startup_peak_utilization = 0.
        self.startup_peak_error_deg = 0.

    def step(self, model, data):
        self.support.step(model, data)
        if self.previous_time is not None and not math.isclose(float(data.time)-self.previous_time,float(model.opt.timestep),rel_tol=0,abs_tol=1e-8):
            raise ValueError('Observer requires every contiguous physics step')
        self.previous_time = float(data.time)
        ctrl = np.clip(data.ctrl, model.actuator_ctrlrange[:,0], model.actuator_ctrlrange[:,1]).copy()
        if self.last_tick is None:
            # This observer intentionally supports only the current unit-gear,
            # fixed-gain affine position actuators, not arbitrary MJCF drives.
            if (model.nu != 10 or not np.allclose(model.actuator_gear[:,0],1) or
                not np.allclose(model.actuator_gear[:,1:],0) or
                np.any(model.actuator_gaintype != 0) or np.any(model.actuator_biastype != 1)):
                raise ValueError('Expected ten unit-gear fixed-gain affine actuators')
            if self.control_dt < model.opt.timestep or not math.isclose(self.control_dt/model.opt.timestep,round(self.control_dt/model.opt.timestep),abs_tol=1e-8):
                raise ValueError('Control interval must align with physics steps')
            self.names = [model.actuator(i).name for i in range(model.nu)]
            self.requested_speed = np.zeros(model.nu)
        tick = int(math.floor((float(data.time)-float(model.opt.timestep)+1e-9)/self.control_dt))
        if tick != self.last_tick:
            if self.last_ctrl is not None:
                self.requested_speed = (ctrl-self.last_ctrl)/((tick-self.last_tick)*self.control_dt)
            self.last_ctrl = ctrl.copy()
            self.last_tick = tick
        velocity = data.actuator_velocity.copy()
        raw = model.actuator_gainprm[:,0]*ctrl + model.actuator_biasprm[:,0] + model.actuator_biasprm[:,1]*data.actuator_length + model.actuator_biasprm[:,2]*velocity
        error = ctrl-data.actuator_length
        enforced = model.actuator_forcerange[:,1].copy()
        if not all(np.isfinite(a).all() for a in (ctrl,velocity,raw,error,self.requested_speed,data.actuator_force,enforced)):
            raise ValueError('Nonfinite motor observation')
        if np.any(enforced<0) or not np.allclose(model.actuator_forcerange[:,0],-enforced):
            raise ValueError('Expected nonnegative symmetric enforced motor limits')
        actual_available = self.stall*np.maximum(0,1-abs(velocity)/self.no_load)
        target_available = self.stall*np.maximum(0,1-abs(self.requested_speed)/self.no_load)
        # Both achieved-speed and intended mean target-speed estimates must
        # leave reserve. This is deliberately conservative, not a claimed
        # inverse-dynamics solution for the requested trajectory.
        available = np.minimum(actual_available,target_available)
        utilization = abs(raw)/np.maximum(available,1e-12)
        if data.time < self.settle:
            self.startup_peak_utilization = max(self.startup_peak_utilization,float(max(utilization)))
            self.startup_peak_error_deg = max(self.startup_peak_error_deg,float(np.rad2deg(max(abs(error)))))
            return
        self.rows.append(np.stack((raw, data.actuator_force.copy(), available, error,
                                  velocity, self.requested_speed.copy(), utilization,enforced)))

    def finish(self):
        if not self.rows:
            raise ValueError('No post-settle motor observations')
        values = np.array(self.rows)
        joints = {}
        for i,name in enumerate(self.names):
            raw, force, available, error, velocity, requested, utilization,enforced = values[:,:,i].T
            joints[name] = dict(peak_utilization=float(max(utilization)),
                rms_tracking_deg=float(np.rad2deg(np.sqrt(np.mean(error**2)))),
                peak_tracking_deg=float(np.rad2deg(max(abs(error)))),
                peak_raw_pd_nm=float(max(abs(raw))),peak_applied_nm=float(max(abs(force))),
                peak_actual_speed_rad_s=float(max(abs(velocity))),peak_requested_speed_rad_s=float(max(abs(requested))),
                fraction_exceeding_reserve=float(np.mean(utilization>LIMITS['max_utilization']+1e-9)),
                fraction_exceeding_envelope=float(np.mean(utilization>1.+1e-9)),
                fraction_exceeding_enforced_limit=float(np.mean(abs(raw)>enforced+1e-9)))
        peaks = {k:max(v[k] for v in joints.values()) for k in ('peak_utilization','rms_tracking_deg','peak_tracking_deg')}
        gates = dict(torque_reserve=peaks['peak_utilization']<=LIMITS['max_utilization']+1e-9,
                     tracking_rms=peaks['rms_tracking_deg']<=LIMITS['rms_tracking_deg']+1e-9,
                     tracking_peak=peaks['peak_tracking_deg']<=LIMITS['peak_tracking_deg']+1e-9,
                     speeds_below_no_load=all(max(j['peak_actual_speed_rad_s'],j['peak_requested_speed_rad_s'])<self.no_load for j in joints.values()),
                     no_enforced_saturation=all(j['fraction_exceeding_enforced_limit']==0 for j in joints.values()))
        result = self.support.finish()
        result['motor_reserve'] = dict(valid=all(gates.values()),gates=gates,limits=dict(LIMITS),
            samples=len(values),joints=joints,**peaks,
            startup_peak_utilization=self.startup_peak_utilization,startup_peak_tracking_deg=self.startup_peak_error_deg,
            qualification_window='Post-settle motion only; startup reported separately and not qualified',
            assumption='Raw model PD effort divided by minimum estimated torque at achieved speed and mean slew-limited target speed. Not measured load FoS or thermal qualification.')
        return result

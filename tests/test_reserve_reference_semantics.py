"""Kinematic counterexamples, not proof of dynamic or hardware feasibility.

A timed move's endpoint is a future target. Comparing its intermediate ideal
positions to that endpoint differs from time-aligned trajectory tracking.
"""
import numpy as np
import pytest


def test_perfect_twenty_ms_ramp_can_fail_held_endpoint_rms_gate():
    interval=.020;speed=5.;dt=.002
    elapsed=np.arange(1,11)*dt
    intended=speed*elapsed
    actual=intended.copy()
    endpoint=speed*interval
    aligned=actual-intended
    held_error=endpoint-actual
    rms_deg=np.rad2deg(np.sqrt(np.mean(held_error**2)))
    peak_deg=np.rad2deg(max(abs(held_error)))
    assert max(abs(aligned))==0
    assert rms_deg>3
    assert peak_deg<6 # Do not falsely claim horizon alone violates peak6°.
    assert peak_deg==pytest.approx(np.rad2deg(.09))
    # The reference choice adds an intentional future horizon, not actual lag.
    assert np.rad2deg(endpoint)==pytest.approx(5.7295779513)


def test_raw_pd_effort_is_not_a_gain_independent_load_measurement():
    speed=5.;interval=.02;elapsed=np.arange(1,11)*.002
    error=speed*(interval-elapsed)
    raw=18*error-.7*speed
    alternate_gain=36*error-.35*speed
    # Same kinematics/endpoint, different arbitrarily chosen model gains.
    assert not np.allclose(raw,alternate_gain)
    assert raw[-1]==pytest.approx(-3.5)
    capacity=1.4709975*(1-speed/5.8177642)
    assert max(abs(raw))/capacity>1
    # This is a reference/controller counterexample; no dynamic load is inferred.

import numpy as np
import pytest
from me193.sim.timed_reference import TimedReference


def test_previous_reference_midpoint_endpoint_and_continuity():
    ramp = TimedReference([0.])
    ramp.command([.1], 0., .02, [.04])
    assert ramp.value(0.) == pytest.approx([0.])
    assert ramp.value(.01) == pytest.approx([.05])
    assert ramp.value(.02) == pytest.approx([.1])
    assert ramp.slope == pytest.approx([5.])
    ramp.command([.2], .02, .02, [.03])
    assert ramp.value(.02) == pytest.approx([.1])
    assert ramp.value(.03) == pytest.approx([.15])


def test_measured_replanning_is_explicitly_different():
    ramp = TimedReference([0.], 'measured_angle')
    ramp.command([.1], 0., .02, [.04])
    assert ramp.value(.01) == pytest.approx([.07])
    assert ramp.slope == pytest.approx([3.])
    ramp.command([.2], .02, .02, [.06])
    assert ramp.value(.02) == pytest.approx([.06])
    assert ramp.slope == pytest.approx([7.])


def test_interrupted_previous_reference_does_not_jump():
    ramp = TimedReference([0.])
    ramp.command([.1], 0., .02, [0.])
    ramp.command([-.1], .01, .02, [0.])
    assert ramp.value(.01) == pytest.approx([.05])
    assert ramp.value(.03) == pytest.approx([-.1])


@pytest.mark.parametrize('endpoint,duration', [([float('nan')], .02), ([.1], 0.), ([.1], float('inf'))])
def test_bad_commands_fail(endpoint, duration):
    with pytest.raises(ValueError):
        TimedReference([0.]).command(endpoint, 0., duration, [0.])

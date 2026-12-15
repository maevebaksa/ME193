import math
from pathlib import Path
import json

import pytest

from me193.robot.imu import Complementary, Reader, level
from me193.leg_coordinates import planar_fk
from scripts.build_inverted import pose


def test_filter_gravity_gyro_shock_and_dropout():
    f = Complementary()
    still = (0, 0, 9.807)
    zero = (0, 0, 0)
    assert f.update(0,still,zero) == (0,0,0)
    assert f.update(.01,(0,20,10),(1,0,0))[1] == pytest.approx(.01)
    for i in range(2,202):
        f.update(i*.01,still,zero)
    assert abs(f.roll)<.0002
    assert f.update(3,(0,0,-9.807),zero) is None
    assert f.update(4,(-1,0,9.8),zero)[2] == pytest.approx(math.atan2(1,9.8))
    with pytest.raises(ValueError):
        f.update(5,still,(math.nan,0,0))


def test_mount():
    assert Reader([1,-2,-3]).transform((2,3,-10)) == (2,-3,10)
    for axes in ([1,2,-3],[1,1,3]):
        with pytest.raises(ValueError):
            Reader(axes)


def test_inverted_correction_sign_and_timeout():
    cfg = json.loads((Path(__file__).resolve().parents[1]/'configs/robot-forward120.json').read_text())
    q = pose(.12)
    def depth(q,leg):
        return -planar_fk(q[leg+'_hip'],q[leg+'_knee'])[1]
    for signal, longer, shorter in [((0,.18,0),'fl','fr'),((0,0,.18),'fr','rr')]:
        after = level(cfg,q,signal,.01)
        assert depth(after,longer)-depth(q,longer) == pytest.approx(.002)
        assert depth(after,shorter)-depth(q,shorter) == pytest.approx(-.002)
        assert level(cfg,q,signal,.1) == q
        assert level(cfg,q,None,.01) == q


def test_feedback_is_opt_in_and_falls_back_on_stale_samples():
    from scripts.build_inverted import fast
    from scripts.trot_replay import Replay

    def drive(enabled, timestamp):
        replay = Replay(fast(), 1.)
        runtime = replay.runtime
        if enabled is not None:
            runtime.imu = Reader([1,-2,-3])
            runtime.imu.sample = timestamp,.04,0.
            runtime.config['imu_level'] = enabled
        for i in range(1,11):
            q = replay(i*.02,runtime.hardware.positions.copy())
        return q

    baseline = drive(None,0)
    assert drive(False,.15) == baseline
    assert drive(True,-1) == baseline
    assert drive(True,.15) != baseline

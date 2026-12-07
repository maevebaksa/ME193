import copy
import math
import unittest
from me193.sim.paddle import (JOINTS, REAR_JOINTS, ARM_JOINTS, make_paddle_gait,
    sample_paddle, validate_paddle, speed_bounds, FRICTION_SCENARIOS)


def profile():
    return {'model_id': 'test-paddle', 'joints': {name: {
        'neutral_rad': .5 if name.endswith('knee') else 0.,
        'direction': -1 if name.startswith('fr_') else 1,
        'min_rad': -1.5, 'max_rad': 1.5} for name in JOINTS}}


class PaddleTests(unittest.TestCase):
    def test_front_only_across_modes_and_directions(self):
        for mode in ('alternating', 'synchronized'):
            gait = make_paddle_gait(profile(), mode=mode, rear_pose={'rl_hip': .2}, arm_pose={'arm_l': .3})
            for command in ('forward', 'backward', 'left', 'right'):
                samples = [sample_paddle(gait, i/100, command) for i in range(301)]
                for name in REAR_JOINTS+ARM_JOINTS:
                    self.assertEqual({s[name] for s in samples}, {gait['paddle']['fixed_joints'][name]})
                for name in ('fl_hip','fr_hip','fl_knee','fr_knee'):
                    self.assertGreater(max(s[name] for s in samples)-min(s[name] for s in samples), .1)
                for s in samples:
                    self.assertTrue(all(-1.5 <= x <= 1.5 for x in s.values()))

    def test_mode_phase_respects_mirrored_joint_signs(self):
        gait = make_paddle_gait(profile(), mode='synchronized')
        for time in (.1, .5, 1):
            sample = sample_paddle(gait, time)
            self.assertAlmostEqual(sample['fl_hip'], -sample['fr_hip'])
        gait = make_paddle_gait(profile(), mode='alternating')
        sample = sample_paddle(gait, 0)
        self.assertNotAlmostEqual(sample['fl_hip'], -sample['fr_hip'])

    def test_continuous_cycle_and_stance_recovery_boundary(self):
        gait = make_paddle_gait(profile())
        for phase in (0, gait['paddle']['duty_factor'], 1):
            t = phase/gait['frequency_hz']
            before, after = sample_paddle(gait,t-1e-7), sample_paddle(gait,t+1e-7)
            for name in JOINTS:
                self.assertLess(abs(before[name]-after[name]),1e-5)

    def test_rejects_tampered_motion_on_rear(self):
        gait = make_paddle_gait(profile())
        gait['joints']['rl_hip']['amplitude_rad'] = .1
        with self.assertRaises(ValueError): validate_paddle(gait)

    def test_rejects_limit_excess_unknown_inputs_and_nan(self):
        bad = profile()
        bad['joints']['fl_hip']['max_rad'] = .01
        with self.assertRaises(ValueError): make_paddle_gait(bad)
        for parameters in ({'frequency_hz':float('nan')},{'duty_factor':1},{'unused':1}):
            with self.assertRaises(ValueError): make_paddle_gait(profile(),parameters)
        with self.assertRaises(ValueError): make_paddle_gait(profile(), rear_pose={'fl_hip':0})

    def test_speed_bound_and_friction_are_explicit(self):
        gait = make_paddle_gait(profile())
        bounds = speed_bounds(gait)
        self.assertLess(max(bounds.values()),5.8177642)
        self.assertTrue(all(bounds[n] == 0 for n in REAR_JOINTS+ARM_JOINTS))
        self.assertLess(FRICTION_SCENARIOS['rear_sliding']['rear'][0],FRICTION_SCENARIOS['rear_sliding']['front'][0])
        delta = 1e-5
        for i in range(500):
            t=i/100
            a,b=sample_paddle(gait,t),sample_paddle(gait,t+delta)
            for name in JOINTS:
                self.assertLessEqual(abs(b[name]-a[name])/delta,bounds[name]+1e-5)


if __name__ == '__main__':
    unittest.main()

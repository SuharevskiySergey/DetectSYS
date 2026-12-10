import unittest
from dataclasses import replace

from beholder_support_reaction_review import (
    CalibrationCase, ReactionBinding, ReactionStep, review_calibration_window,
)


class SupportReactionReviewTests(unittest.TestCase):
    def setUp(self):
        self.binding = ReactionBinding('world', 'mass', 'calibration', 'test', 'reserve')
        self.settings = dict(first_step=8, expected_steps=2, max_duration_s=.5,
                             mass_kg=10, gravity_down_mps2=10, unloaded_max_n=1,
                             loaded_min_n=5, balance_tolerance_n=2,
                             speed_limit_mps=.01, acceleration_limit_mps2=.1)

    def window(self, test_n, reserve_n):
        return [ReactionStep(self.binding, i, dt, test_n * dt, reserve_n * dt,
                             0, 0, True, False) for i, dt in ((8, .125), (9, .25))]

    def review(self, case, steps, **overrides):
        return review_calibration_window(self.binding, case, steps, **(self.settings | overrides))

    def test_three_independent_controls(self):
        for case, test, reserve in ((CalibrationCase.TEST_ONLY, 100, 0),
                                    (CalibrationCase.RESERVE_ONLY, 0, 100),
                                    (CalibrationCase.BOTH, 70, 30)):
            with self.subTest(case=case):
                result = self.review(case, self.window(test, reserve))
                self.assertTrue(result.passed)
                self.assertEqual((result.test_force_n, result.reserve_force_n), (test, reserve))

    def test_time_weighted_mean_not_average_of_step_forces(self):
        rows = [self.window(60, 40)[0], self.window(90, 10)[1]]
        result = self.review(CalibrationCase.BOTH, rows)
        self.assertTrue(result.passed)
        self.assertEqual((result.test_force_n, result.reserve_force_n), (80, 20))

    def test_weight_balance_and_wrong_channel_fail_separately(self):
        for test, reserve, reason in ((90, 0, 'weight_balance'), (0, 100, 'control_reaction'),
                                      (102, -2, 'control_reaction')):
            with self.subTest(reason=reason, test=test):
                result = self.review(CalibrationCase.TEST_ONLY, self.window(test, reserve))
                self.assertFalse(result.passed)
                self.assertEqual(result.reason, reason)

    def test_nonsteady_sample_fails_even_when_force_balance_passes(self):
        rows = self.window(100, 0)
        rows[-1] = replace(rows[-1], vz_after_mps=.04)
        result = self.review(CalibrationCase.TEST_ONLY, rows)
        self.assertFalse(result.passed)
        self.assertEqual(result.reason, 'not_steady')

    def test_refuses_missing_and_misaligned_steps(self):
        first, second = self.window(100, 0)
        for rows in ([second], [first, first], [first, replace(second, index=10)],
                     [first, replace(second, vz_before_mps=.001)]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                self.review(CalibrationCase.TEST_ONLY, rows)

    def test_refuses_wrong_identity_or_unproven_capture(self):
        first, second = self.window(100, 0)
        for change in (dict(binding=replace(self.binding, configuration_id='other')),
                       dict(capture_complete=False), dict(unexpected_load_path=True),
                       dict(reserve_impulse_ns=float('nan')), dict(dt_s=0)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.review(CalibrationCase.TEST_ONLY, [first, replace(second, **change)])

    def test_refuses_invalid_budgets(self):
        for overrides in (dict(max_duration_s=.25), dict(loaded_min_n=1),
                          dict(balance_tolerance_n=101), dict(speed_limit_mps=True)):
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                self.review(CalibrationCase.TEST_ONLY, self.window(100, 0), **overrides)

"""Prepared standalone curvature cases; no Unreal or asset operations."""

import math
import unittest

from lapa5_eyelid_curvature_review import sample_segment_curvature


class EyelidCurvatureReviewTests(unittest.TestCase):
    def test_equal_anchors_are_projected_circle(self):
        for opening in (0.2, 0.5, 1.0):
            for sector in range(3):
                for u in (0.0, 0.37, 1.0):
                    read = sample_segment_curvature((opening,) * 3, sector, u)
                    self.assertEqual(read.angle_radians, opening)
                    self.assertEqual(read.first_derivative, 0.0)
                    self.assertEqual(read.second_derivative, 0.0)
                    self.assertTrue(read.regular)
                    self.assertAlmostEqual(read.curvature_numerator_unit,
                                           math.sin(opening) ** 2, delta=1e-14)

    def test_closed_projection_is_not_regular(self):
        for sector in range(3):
            for u in (0.0, 0.5, 1.0):
                read = sample_segment_curvature((0, 0, 0), sector, u)
                self.assertFalse(read.regular)
                self.assertEqual(read.projected_radius_unit, 0.0)
                self.assertEqual(read.curvature_numerator_unit, 0.0)

    def test_anchor_limits_agree_only_through_first_derivative(self):
        controls = (0.2, 1.0, 0.6)
        for sector in range(3):
            left = sample_segment_curvature(controls, (sector - 1) % 3, 1.0)
            right = sample_segment_curvature(controls, sector, 0.0)
            self.assertAlmostEqual(left.angle_radians, right.angle_radians, delta=1e-14)
            self.assertEqual(left.first_derivative, 0.0)
            self.assertEqual(right.first_derivative, 0.0)
            self.assertNotAlmostEqual(left.second_derivative, right.second_derivative,
                                      delta=1e-12)

    def test_interior_derivatives_match_central_differences(self):
        controls = (0.2, 1.0, 0.6)
        step = 1e-5
        angular_step = step * math.tau / 3.0
        for sector in range(3):
            for u in (0.2, 0.5, 0.8):
                before = sample_segment_curvature(controls, sector, u - step)
                read = sample_segment_curvature(controls, sector, u)
                after = sample_segment_curvature(controls, sector, u + step)
                first = (after.angle_radians - before.angle_radians) / (2 * angular_step)
                second = (after.first_derivative - before.first_derivative) / (2 * angular_step)
                self.assertAlmostEqual(read.first_derivative, first, delta=1e-8)
                self.assertAlmostEqual(read.second_derivative, second, delta=1e-8)

    def test_low_anchor_can_be_locally_concave(self):
        # Analytic one-sided endpoint criterion, not a sampled screenshot claim.
        read = sample_segment_curvature((0.2, 1.0, 0.6), 0, 0.0)
        width = math.tau / 3.0
        second = 6.0 * (1.0 - 0.2) / (width * width)
        expected = math.sin(0.2) ** 2 - math.sin(0.2) * math.cos(0.2) * second
        self.assertTrue(read.regular)
        self.assertAlmostEqual(read.curvature_numerator_unit, expected, delta=1e-14)
        self.assertLess(read.curvature_numerator_unit, 0.0)

    def test_clamps_and_invalid_inputs(self):
        self.assertEqual(sample_segment_curvature((-1, 2, 0.6), 0, 0.4, 9),
                         sample_segment_curvature((0, 1, 0.6), 0, 0.4, 1.4))
        for sector in (True, -1, 3, 0.0, None):
            with self.subTest(sector=sector), self.assertRaises(ValueError):
                sample_segment_curvature((0.2, 1, 0.6), sector, 0.5)
        for u in (True, -0.1, 1.1, math.nan, math.inf, None):
            with self.subTest(fraction=u), self.assertRaises(ValueError):
                sample_segment_curvature((0.2, 1, 0.6), 0, u)
        for controls in ((0, 1), (0, True, 1), (0, math.nan, 1), None):
            with self.subTest(controls=controls), self.assertRaises(ValueError):
                sample_segment_curvature(controls, 0, 0.5)
        for maximum in (True, math.nan, math.inf, None):
            with self.subTest(maximum=maximum), self.assertRaises(ValueError):
                sample_segment_curvature((0.2, 1, 0.6), 0, 0.5, maximum)


if __name__ == "__main__":
    unittest.main()

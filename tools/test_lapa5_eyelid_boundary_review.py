"""Source-prepared numerical diagnostic tests; no Unreal or asset generation."""

import math
import unittest

from lapa5_eyelid_boundary_review import compare_boundary_resolutions, review_boundary


class EyelidBoundaryReviewTests(unittest.TestCase):
    def test_circle_midpoint_matches_analytic_sagitta(self):
        for longitudes in (3, 16, 64, 128):
            for opening in (0.2, 0.5, 1.0):
                radius = 27.0
                read = review_boundary([opening] * 3, longitudes, 1, radius)
                expected = radius * math.sin(opening) * (1.0 - math.cos(math.pi / longitudes))
                self.assertAlmostEqual(read.max_sampled_distance_cm, expected, delta=1e-12)
                self.assertAlmostEqual(read.rms_sampled_distance_cm, expected, delta=1e-12)
                self.assertEqual(read.evaluated_points, longitudes)
                self.assertEqual(read.collapsed_sample_count, 0)

    def test_circle_error_decreases_with_resolution(self):
        results = compare_boundary_resolutions((0.5, 0.5, 0.5), samples_per_edge=1)
        self.assertEqual(tuple(r.longitudes for r in results), (64, 128, 256))
        for earlier, later in zip(results, results[1:]):
            self.assertGreater(earlier.max_sampled_distance_cm, later.max_sampled_distance_cm)
            self.assertGreater(later.max_sampled_distance_cm, 0)
        # This is an analytic-circle expectation, not a universal convergence
        # proof for every asymmetric profile or choice of sampled points.

    def test_local_radius_scales_positional_error(self):
        base = review_boundary((0.2, 1.0, 0.6), 32, 5, radius_cm=27.0)
        scaled = review_boundary((0.2, 1.0, 0.6), 32, 5, radius_cm=81.0)
        self.assertAlmostEqual(scaled.max_sampled_distance_cm,
                               3.0 * base.max_sampled_distance_cm, delta=1e-12)
        self.assertAlmostEqual(scaled.rms_sampled_distance_cm,
                               3.0 * base.rms_sampled_distance_cm, delta=1e-12)
        self.assertEqual(base.evaluated_points, scaled.evaluated_points)
        self.assertEqual(base.worst_phi_radians, scaled.worst_phi_radians)

    def test_closed_rim_is_counted_not_certified(self):
        read = review_boundary((0, 0, 0), 64, 8)
        self.assertEqual(read.evaluated_points, 512)
        self.assertEqual(read.collapsed_sample_count, 512)
        self.assertEqual(read.max_sampled_distance_cm, 0)
        self.assertEqual(read.rms_sampled_distance_cm, 0)
        # No assertion about thickness, triangle validity, occlusion or collision.

    def test_asymmetric_report_is_finite_and_bounded(self):
        read = review_boundary((0.2, 1.0, 0.6), 64, 8, radius_cm=27)
        self.assertEqual(read.longitudes, 64)
        self.assertEqual(read.samples_per_edge, 8)
        self.assertEqual(read.evaluated_points, 512)
        self.assertEqual(read.collapsed_sample_count, 0)
        self.assertTrue(math.isfinite(read.max_sampled_distance_cm))
        self.assertTrue(math.isfinite(read.rms_sampled_distance_cm))
        self.assertGreater(read.max_sampled_distance_cm, 0)
        self.assertGreaterEqual(read.max_sampled_distance_cm, read.rms_sampled_distance_cm)
        self.assertLessEqual(read.max_sampled_distance_cm, 2 * read.radius_cm)
        self.assertGreaterEqual(read.worst_phi_radians, 0)
        self.assertLess(read.worst_phi_radians, math.tau)

    def test_periodic_phase_preserves_sampled_error(self):
        base = review_boundary((0.2, 1.0, 0.6), 32, 3, phase=0.37)
        for phase in (0.37 + math.tau, 0.37 - math.tau):
            shifted = review_boundary((0.2, 1.0, 0.6), 32, 3, phase=phase)
            self.assertAlmostEqual(base.max_sampled_distance_cm,
                                   shifted.max_sampled_distance_cm, delta=1e-12)
            self.assertAlmostEqual(base.rms_sampled_distance_cm,
                                   shifted.rms_sampled_distance_cm, delta=1e-12)

    def test_invalid_counts_radius_and_profile_refuse(self):
        for count in (True, 2, 4097, -1, 64.0, None):
            with self.subTest(longitudes=count), self.assertRaises(ValueError):
                review_boundary((0, 1, 0.5), longitudes=count)
        for count in (True, 0, 65, -1, 8.0, None):
            with self.subTest(samples=count), self.assertRaises(ValueError):
                review_boundary((0, 1, 0.5), samples_per_edge=count)
        for radius in (True, 0, -1, 1e7, math.nan, math.inf, "27", None, 10 ** 400):
            with self.subTest(radius=repr(radius)), self.assertRaises(ValueError):
                review_boundary((0, 1, 0.5), radius_cm=radius)
        for controls in ((0, 1), (0, math.nan, 0), (0, True, 0)):
            with self.assertRaises(ValueError):
                review_boundary(controls)
        for kwargs in ({"phase": math.inf}, {"max_aperture": math.nan}):
            with self.assertRaises(ValueError):
                review_boundary((0, 1, 0.5), **kwargs)

    def test_comparison_prevalidates_resolution_list(self):
        for resolutions in ((), (64,) * 9, (64, 0), (64, True), "64", None):
            with self.subTest(resolutions=resolutions), self.assertRaises(ValueError):
                compare_boundary_resolutions((0.2, 1.0, 0.6), resolutions=resolutions)
        read = compare_boundary_resolutions((0.5, 0.5, 0.5), resolutions=(16,), samples_per_edge=1)
        self.assertIsInstance(read, tuple)
        self.assertEqual(len(read), 1)
        self.assertEqual(read[0].longitudes, 16)


if __name__ == "__main__":
    unittest.main()

"""Source-prepared tests for the unconnected aperture model; no Unreal calls."""

import math
import unittest

from lapa5_eyelid_aperture import ApertureSample, rim_normal, sample_aperture


class ThreePointApertureTests(unittest.TestCase):
    def test_equal_controls_reproduce_symmetric_aperture(self):
        for opening in (0.0, 0.25, 0.5, 1.0):
            for maximum in (0.01, 1.0, 1.4):
                for index in range(49):
                    sample = sample_aperture(index * math.tau / 48,
                                             [opening] * 3, maximum, phase=0.37)
                    self.assertAlmostEqual(sample.angle_radians, maximum * opening, places=13)
                    self.assertEqual(sample.derivative_per_radian, 0.0)

    def test_anchor_values_and_explicit_phase(self):
        values = (0.2, 0.8, 0.4)
        for phase in (0.0, 0.37, -0.91):
            for index, opening in enumerate(values):
                sample = sample_aperture(phase + index * math.tau / 3,
                                         values, 1.2, phase)
                self.assertAlmostEqual(sample.angle_radians, 1.2 * opening, places=12)
                self.assertAlmostEqual(sample.derivative_per_radian, 0.0, places=12)

    def test_periodicity_and_phase_shift(self):
        values = (0.1, 0.9, 0.3)
        for phi in (-7.1, -0.2, 0.0, 0.4, 5.7):
            original = sample_aperture(phi, values, phase=0.2)
            for turns in (-3, -1, 1, 4):
                shifted = sample_aperture(phi + turns * math.tau, values, phase=0.2)
                self.assertAlmostEqual(original.angle_radians, shifted.angle_radians, places=12)
                self.assertAlmostEqual(original.derivative_per_radian,
                                       shifted.derivative_per_radian, places=12)
            moved = sample_aperture(phi + 0.7, values, phase=0.9)
            self.assertAlmostEqual(original.angle_radians, moved.angle_radians, places=12)

    def test_each_segment_stays_between_its_anchors(self):
        values = (0.0, 1.0, 0.35)
        width = math.tau / 3
        for segment in range(3):
            a, b = values[segment], values[(segment + 1) % 3]
            samples = [sample_aperture((segment + index / 40) * width,
                                       values).angle_radians for index in range(41)]
            for value in samples:
                self.assertGreaterEqual(value, min(a, b) - 1e-13)
                self.assertLessEqual(value, max(a, b) + 1e-13)
            direction = 1 if b >= a else -1
            self.assertTrue(all(direction * (right - left) >= -1e-13
                                for left, right in zip(samples, samples[1:])))

    def test_analytic_derivative_matches_central_difference(self):
        values = (0.15, 0.8, 0.4)
        epsilon = 1e-6
        for phi in (0.3, 1.1, 2.8, 4.0, 5.2):
            left = sample_aperture(phi - epsilon, values, 1.2).angle_radians
            right = sample_aperture(phi + epsilon, values, 1.2).angle_radians
            sample = sample_aperture(phi, values, 1.2)
            self.assertAlmostEqual(sample.derivative_per_radian,
                                   (right - left) / (2 * epsilon), delta=1e-8)

    def test_c1_at_all_anchors_including_wrap_seam(self):
        values = (0.15, 0.8, 0.4)
        epsilon = 1e-7
        for index in range(4):
            phi = index * math.tau / 3
            anchor = values[index % 3]
            for offset in (-epsilon, 0.0, epsilon):
                sample = sample_aperture(phi + offset, values)
                self.assertAlmostEqual(sample.angle_radians, anchor, delta=1e-12)
                self.assertAlmostEqual(sample.derivative_per_radian, 0.0, delta=1e-6)

    def test_finite_controls_and_maximum_are_clamped(self):
        for phi in (0.0, 0.6, 2.4, 4.7):
            clamped = sample_aperture(phi, (-2, 3, 0.5), 7)
            expected = sample_aperture(phi, (0, 1, 0.5), 1.4)
            self.assertEqual(clamped, expected)
        self.assertAlmostEqual(sample_aperture(0, (1, 1, 1), -9).angle_radians, 0.01)

    def test_invalid_inputs_are_refused(self):
        for value in (math.nan, math.inf, -math.inf, True, "0.5", None, 10 ** 400):
            with self.subTest(value=repr(value)):
                for operation in (
                    lambda: sample_aperture(value, (0, 0, 0)),
                    lambda: sample_aperture(0, (0, value, 0)),
                    lambda: sample_aperture(0, (0, 0, 0), max_aperture=value),
                    lambda: sample_aperture(0, (0, 0, 0), phase=value),
                ):
                    with self.assertRaises(ValueError):
                        operation()
        for controls in ((), (0, 1), (0, 1, 0, 1), "000", None, iter((0, 0, 0))):
            with self.assertRaises(ValueError):
                sample_aperture(0, controls)

    def test_rim_normal_is_unit_and_perpendicular_to_boundary(self):
        values = (0.2, 0.9, 0.45)
        for phi in (0.3, 1.0, 2.8, 4.1, 5.2):
            sample = sample_aperture(phi, values)
            normal = rim_normal(phi, sample)
            a, derivative = sample.angle_radians, sample.derivative_per_radian
            radial = (math.sin(a) * math.cos(phi), math.sin(a) * math.sin(phi), math.cos(a))
            e_theta = (math.cos(a) * math.cos(phi), math.cos(a) * math.sin(phi), -math.sin(a))
            e_phi = (-math.sin(phi), math.cos(phi), 0)
            tangent = tuple(derivative * t + math.sin(a) * p for t, p in zip(e_theta, e_phi))
            self.assertAlmostEqual(sum(x * x for x in normal), 1, places=12)
            self.assertAlmostEqual(sum(n * r for n, r in zip(normal, radial)), 0, places=12)
            self.assertAlmostEqual(sum(n * t for n, t in zip(normal, tangent)), 0, places=12)
            self.assertLess(sum(n * t for n, t in zip(normal, e_theta)), 0)

    def test_symmetric_normal_and_closed_display_fallback(self):
        for phi in (0.0, 0.7, 2.4, 5.7):
            for opening in (0.0, 0.4, 1.0):
                sample = sample_aperture(phi, [opening] * 3)
                normal = rim_normal(phi, sample)
                expected = (-math.cos(opening) * math.cos(phi),
                            -math.cos(opening) * math.sin(phi), math.sin(opening))
                for actual, target in zip(normal, expected):
                    self.assertAlmostEqual(actual, target, places=12)
        # Finite fallback is not a topology/collision assertion.

    def test_extreme_finite_angles_and_derivative_remain_finite(self):
        sample = sample_aperture(1e308, (0, 1, 0.5), phase=-1e308)
        self.assertTrue(math.isfinite(sample.angle_radians))
        self.assertTrue(math.isfinite(sample.derivative_per_radian))
        self.assertGreaterEqual(sample.angle_radians, 0)
        self.assertLessEqual(sample.angle_radians, 1)
        for derivative in (-1e308, 1e308):
            normal = rim_normal(0.4, ApertureSample(0.5, derivative, 0))
            self.assertTrue(all(math.isfinite(x) for x in normal))
            self.assertAlmostEqual(sum(x * x for x in normal), 1, places=12)
        # Finite arithmetic only, not precision guarantees for huge-angle phase.

    def test_invalid_normal_samples_are_refused(self):
        for sample in (None, (0.5, 0, 0), ApertureSample(-0.1, 0, 0),
                       ApertureSample(1.5, 0, 0), ApertureSample(math.nan, 0, 0),
                       ApertureSample(0.5, math.inf, 0)):
            with self.assertRaises(ValueError):
                rim_normal(0, sample)
        with self.assertRaises(ValueError):
            rim_normal(math.inf, ApertureSample(0.5, 0, 0))


if __name__ == "__main__":
    unittest.main()

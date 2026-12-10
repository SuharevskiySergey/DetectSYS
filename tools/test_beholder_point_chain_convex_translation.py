from fractions import Fraction
from itertools import product
import unittest

from beholder_point_chain_convex_translation import (
    certify_convex_y_exit, certify_nonincreasing_planar_penetration, review_convex_y_translation,
)


class ConvexTranslationTests(unittest.TestCase):
    def review(self, end_y=(-3, 3), **changes):
        args = dict(vertices=tuple(product((0, 100), end_y, (-2, 2))),
                    box_min=(45, -3, -3), box_max=(55, 3, 3),
                    final_x_cm=-1, final_y_cm=15, model_guard_cm=.125)
        return review_convex_y_translation(**(args | changes))

    def test_aligned_vertical_edges_use_left_limit(self):
        result = self.review()
        self.assertEqual(result.initial_area_slope_cm, Fraction(-4))
        self.assertEqual(result.final_y_gap_cm, Fraction(9))
        self.assertEqual(result.cross_section_vertices, 4)

    def test_initial_plateau_and_asymmetry(self):
        self.assertEqual(self.review((-1, 2)).initial_area_slope_cm, 0)
        self.assertLess(self.review((-2, 4)).initial_area_slope_cm, 0)
        with self.assertRaisesRegex(ValueError, 'initially increases'):
            self.review((-4, 2))

    def test_rejects_lost_span_or_insufficient_final_gap(self):
        with self.assertRaisesRegex(ValueError, 'axial end planes'):
            self.review(final_x_cm=-45)
        with self.assertRaisesRegex(ValueError, 'Final projected separation'):
            self.review(final_y_cm=6.125)

    def test_rejects_different_end_hulls(self):
        vertices = tuple(product((0,), (-3, 3), (-2, 2))) + tuple(product((100,), (-3, 4), (-2, 2)))
        with self.assertRaisesRegex(ValueError, 'identical'):
            self.review(vertices=vertices)


class ConvexContactExitTests(unittest.TestCase):
    def certify(self, **changes):
        args = dict(vertices=tuple(product((0,), (-3, 3), (-2, 2)))
                    + tuple(product((100,), (-3, 4), (-2, 2))),
                    box_min=(45, -3, -3), box_max=(55, 3, 3),
                    final_x_cm=-1, final_y_cm=15, model_guard_cm=.125)
        return certify_convex_y_exit(**(args | changes))

    def test_exit_supported_for_different_end_hulls(self):
        result = self.certify()
        self.assertEqual(result.contact_exit_y_cm, Fraction(6))
        self.assertEqual(result.final_y_gap_cm, Fraction(9))

    def test_refuses_lost_x_witness_and_non_strict_final_gap(self):
        with self.assertRaisesRegex(ValueError, 'Witness leaves'):
            self.certify(final_x_cm=-5)
        with self.assertRaisesRegex(ValueError, 'Final projected separation'):
            self.certify(final_y_cm=6.125)

    def test_refuses_flat_hull(self):
        with self.assertRaisesRegex(ValueError, 'full-dimensional'):
            self.certify(vertices=tuple(product((0, 100), (-3, 3), (0,))))


class PlanarPenetrationTests(unittest.TestCase):
    PLANES = ((1, 0, 0, 3), (-1, 0, 0, 2), (0, 2, 0, 2),
              (0, -1, 0, 2), (0, 0, 1, 2), (0, 0, -1, 2))

    def test_accepts_nearest_positive_y_plane_and_oblique_planes(self):
        planes = self.PLANES + ((-3, -4, 0, 5), (-3, 4, 0, 5))
        result = certify_nonincreasing_planar_penetration(planes=planes)
        self.assertEqual(result.initial_min_translation_cm, Fraction(1))
        self.assertEqual(result.checked_planes, 8)

    def test_refuses_closer_oblique_plane_without_rounding_rational_offset(self):
        planes = self.PLANES + ((-3, -4, 0, 5 - Fraction(1, 10**30)),)
        with self.assertRaisesRegex(ValueError, 'not an initial minimum-depth witness'):
            certify_nonincreasing_planar_penetration(planes=planes)

    def test_refuses_missing_y_plane_and_noninterior_start(self):
        with self.assertRaisesRegex(ValueError, 'Missing'):
            certify_nonincreasing_planar_penetration(planes=self.PLANES[:2] + self.PLANES[3:])
        with self.assertRaisesRegex(ValueError, 'strictly interior'):
            certify_nonincreasing_planar_penetration(planes=self.PLANES + ((1, 1, 1, 0),))

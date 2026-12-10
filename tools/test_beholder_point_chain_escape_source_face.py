import math
import unittest

from beholder_point_chain_escape_source_face import review_source_face_hull


class SourceFaceHullTests(unittest.TestCase):
    def review(self, **changes):
        hull = tuple((u, y, z) for u in (0, 1) for y in (-5, 5) for z in (-2, 2))
        inputs = dict(vertices=hull, fixed_end=(0, 4, 0), initial_length_cm=30,
                      lift_cm=25, box_min=(-10, -20, -10), box_max=(40, 0, 10), margin_cm=.01)
        return review_source_face_hull(**(inputs | changes))

    def test_prismatic_reference_depends_on_supplied_radial_support(self):
        result = self.review()
        self.assertEqual((result.initial_depth_cm, result.vertex_count), (1, 8))
        self.assertAlmostEqual(result.final_gap_cm, 4 - 150 / math.hypot(30, 25))

    def test_rejects_residual_contact_edge_and_far_face(self):
        for changes in ({"lift_cm": 20}, {"box_max": (35, 0, 10)}, {"box_min": (-10, -.5, -10)}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.review(**changes)

    def test_rejects_out_of_span_vertex_and_no_initial_contact(self):
        invalid = ((-.1, -5, -2), (1, 5, 2), (0, 5, -2), (1, -5, 2))
        with self.assertRaises(ValueError):
            self.review(vertices=invalid)
        with self.assertRaises(ValueError):
            self.review(fixed_end=(0, 5, 0))

import math
import unittest

from beholder_point_chain_face_separation import review_chain_plane_escape_geometry


class ChainPlaneBendTests(unittest.TestCase):
    def review(self, *, lifts=(0, 40, 50), limit=90):
        return review_chain_plane_escape_geometry(
            points=((0, 6, 0), (10, 6, 0), (20, 6, 0)), lifts_cm=lifts,
            diameters_cm=(10, 10), plane_y=0, max_length_cm=50, margin_cm=.01,
            max_bend_degrees=limit,
        )

    def test_same_sign_slopes_peak_inside_transition(self):
        result = self.review()
        self.assertEqual(len(result.sections), 2)
        self.assertEqual(len(result.joints), 1)
        joint = result.joints[0]
        self.assertEqual(joint.point_index, 1)
        self.assertAlmostEqual(joint.peak_fraction, .5)
        self.assertAlmostEqual(joint.peak_degrees, math.degrees(math.atan(2) - math.atan(.5)))

    def test_rejects_peak_even_when_endpoint_is_below_limit(self):
        self.assertLess(math.degrees(math.atan(4) - math.atan(1)), 35)
        with self.assertRaisesRegex(ValueError, 'Joint 1: peak bend'):
            self.review(limit=35)

    def test_opposite_slopes_peak_at_end(self):
        joint, = self.review(lifts=(0, 20, 10), limit=120).joints
        self.assertEqual(joint.peak_fraction, 1)
        self.assertAlmostEqual(joint.peak_degrees, math.degrees(math.atan(2) + math.atan(1)))

    def test_equal_slopes_keep_zero_bend(self):
        joint, = self.review(lifts=(0, 10, 20), limit=0).joints
        self.assertEqual((joint.peak_degrees, joint.peak_fraction), (0, 0))

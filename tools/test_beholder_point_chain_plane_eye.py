import unittest

from beholder_point_chain_face_separation import review_chain_plane_escape_with_tip_eye


class ChainPlaneEyeTests(unittest.TestCase):
    def review(self, **changes):
        inputs = dict(points=((0, 4, 0), (30, 4, 0), (60, 4, 0)), lifts_cm=(0, 25, 0),
                      diameters_cm=(10, 10), plane_y=0, max_length_cm=40, margin_cm=.01,
                      max_bend_degrees=90, eye_radius_cm=3)
        return review_chain_plane_escape_with_tip_eye(**(inputs | changes))

    def test_overlapping_sections_with_clear_eye(self):
        result = self.review()
        self.assertEqual([section.initial_gap_cm for section in result.chain.sections], [-1, -1])
        self.assertEqual((result.minimum_eye_gap_cm, result.final_eye_gap_cm), (1, 1))

    def test_eye_gap_grows_by_tip_lift(self):
        result = self.review(lifts_cm=(0, 25, 8))
        self.assertEqual((result.minimum_eye_gap_cm, result.final_eye_gap_cm), (1, 9))

    def test_rejects_initial_eye_contact_even_when_end_would_clear(self):
        for radius in (4, 5):
            with self.subTest(radius=radius), self.assertRaisesRegex(ValueError, "Eye is not clear"):
                self.review(lifts_cm=(0, 25, 8), eye_radius_cm=radius)

    def test_rejects_invalid_radius_or_insufficient_margin(self):
        for radius in (0, 3.995, float('inf')):
            with self.subTest(radius=radius), self.assertRaises(ValueError):
                self.review(eye_radius_cm=radius)

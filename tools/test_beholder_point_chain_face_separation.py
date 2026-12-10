import unittest

from beholder_point_chain_face_separation import review_box_face_separation


class BoxFaceSeparationTests(unittest.TestCase):
    def review(self, **changes):
        inputs = dict(start_center=(0, 3, 0), end_center=(0, 8, 0), length_cm=40,
                      diameter_cm=10, box_min=(-30, -20, -15), box_max=(30, 0, 15), margin_cm=.01)
        return review_box_face_separation(**(inputs | changes))

    def test_reference_depth_travel_and_exit(self):
        result = self.review()
        self.assertEqual((result.initial_face_depth_cm, result.outward_travel_cm, result.final_face_gap_cm),
                         (2, 5, 3))
        self.assertAlmostEqual(result.exit_fraction, .4)

    def test_rejects_motion_into_face_or_sideways(self):
        for end in ((0, 2, 0), (1, 8, 0)):
            with self.subTest(end=end), self.assertRaises(ValueError):
                self.review(end_center=end)

    def test_rejects_edge_and_far_face(self):
        for changes in ({"length_cm": 60}, {"box_min": (-30, -1, -15)}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.review(**changes)

    def test_requires_real_initial_depth_and_final_gap(self):
        for changes in ({"start_center": (0, 5, 0)}, {"end_center": (0, 5, 0)}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.review(**changes)

import math
import unittest

from beholder_point_chain_face_separation import review_fixed_root_face_separation


class FixedRootFaceTests(unittest.TestCase):
    def review(self, **changes):
        inputs = dict(root=(0, 4, 0), joint=(30, 4, 0), tip=(60, 4, 0),
                      lift_cm=25, diameter_cm=10, box_min=(-10, -20, -10),
                      box_max=(40, 0, 10), margin_cm=.01, max_length_cm=40,
                      max_bend_degrees=90)
        return review_fixed_root_face_separation(**(inputs | changes))

    def test_known_exit_and_final_geometry(self):
        result = self.review()
        self.assertEqual(result.initial_face_depth_cm, 1)
        self.assertAlmostEqual(result.exit_fraction, .9)
        self.assertAlmostEqual(result.final_face_gap_cm, 4 - 150 / math.sqrt(1525))
        self.assertEqual(len(result.final_lengths_cm), 2)
        for length in result.final_lengths_cm:
            self.assertAlmostEqual(length, math.sqrt(1525))
        self.assertAlmostEqual(result.final_bend_degrees, math.degrees(2 * math.atan(25 / 30)))

    def test_rejects_length_or_bend_limit(self):
        for changes in ({"max_length_cm": 39}, {"max_bend_degrees": 75}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.review(**changes)

    def test_rejects_remaining_contact_and_near_edge(self):
        for changes in ({"lift_cm": 20}, {"box_max": (35, 0, 10)}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.review(**changes)

    def test_rejects_nonstraight_start_and_inward_motion(self):
        for changes in ({"joint": (30, 4, 1)}, {"lift_cm": -25}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.review(**changes)

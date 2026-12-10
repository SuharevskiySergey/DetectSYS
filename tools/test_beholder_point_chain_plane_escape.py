import math
import unittest

from beholder_point_chain_face_separation import review_chain_plane_escape


class ChainPlaneEscapeTests(unittest.TestCase):
    def review(self, **changes):
        inputs = dict(points=((0, 4, 0), (30, 4, 0), (60, 4, 0)), lifts_cm=(0, 25, 0),
                      diameters_cm=(10, 10), plane_y=0, max_length_cm=40, margin_cm=.01)
        return review_chain_plane_escape(**(inputs | changes))

    def test_fixed_root_and_tip_can_both_clear_one_plane(self):
        rows = self.review()
        self.assertEqual([r.index for r in rows], [0, 1])
        for row in rows:
            self.assertEqual(row.initial_gap_cm, -1)
            self.assertAlmostEqual(row.final_length_cm, math.sqrt(1525))
            self.assertAlmostEqual(row.final_gap_cm, 4 - 150 / math.sqrt(1525))

    def test_already_clear_section_stays_clear_without_lift(self):
        rows = self.review(diameters_cm=(10, 6), lifts_cm=(0, 25, 25))
        self.assertEqual(rows[1].initial_gap_cm, 1)
        self.assertEqual(rows[1].final_gap_cm, 26)
        self.assertEqual(rows[1].final_length_cm, 30)
        rows = self.review(diameters_cm=(6, 6), lifts_cm=(0, 0, 0))
        self.assertEqual([(r.initial_gap_cm, r.final_gap_cm) for r in rows], [(1, 1), (1, 1)])

    def test_rejects_residual_gap_or_excess_length(self):
        for changes in ({"lifts_cm": (0, 20, 0)}, {"max_length_cm": 39}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.review(**changes)

    def test_rejects_root_motion_inward_points_and_nonstraight_start(self):
        for changes in ({"lifts_cm": (1, 25, 0)}, {"lifts_cm": (0, 25, -1)},
                        {"points": ((0, 4, 0), (30, 4, 1), (60, 4, 0))}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.review(**changes)

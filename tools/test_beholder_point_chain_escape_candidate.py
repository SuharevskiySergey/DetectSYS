import unittest

from beholder_point_chain_escape_candidate import EscapeBox, review_two_section_escape


class EscapeCandidateTests(unittest.TestCase):
    def review(self, **changes):
        inputs = dict(points=((0, 4, 0), (30, 4, 0), (60, 4, 0)), lift_cm=25,
                      diameters_cm=(10, 4), eye_radius_cm=3, max_length_cm=40,
                      max_bend_degrees=90, margin_cm=.01,
                      contact_box=EscapeBox("actor:primary", (-10, -20, -10), (40, 0, 10)),
                      other_boxes=())
        return review_two_section_escape(**(inputs | changes))

    def test_reproducible_single_contact_candidate(self):
        result = self.review(other_boxes=(EscapeBox("far", (70, 15, 0), (72, 16, 1)),))
        self.assertEqual(result.verdict, "MODEL_ONLY")
        self.assertAlmostEqual(result.contact.exit_fraction, .9)
        self.assertEqual(result.chain.minimum_eye_gap_cm, 1)

    def test_rejects_second_component_of_same_actor(self):
        result = self.review(other_boxes=(EscapeBox("actor:sibling", (28, 16, -1), (31, 18, 1)),))
        self.assertEqual((result.verdict, result.blocked_by, result.blocked_part),
                         ("PREDICTED_BLOCK", "actor:sibling", 0))

    def test_checks_eye_independently(self):
        result = self.review(other_boxes=(EscapeBox("eye obstacle", (62.5, 4, 0), (63, 5, 1)),))
        self.assertEqual((result.verdict, result.blocked_part), ("PREDICTED_BLOCK", "eye"))

    def test_rejects_duplicate_component_and_unadmitted_initial_contact(self):
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            self.review(other_boxes=(EscapeBox("actor:primary", (70, 0, 0), (71, 1, 1)),))
        with self.assertRaisesRegex(ValueError, "Second section"):
            self.review(diameters_cm=(10, 10))

    def test_refinement_removes_empty_corner_of_coarse_bounds(self):
        corner = EscapeBox("empty corner", (1, 23, -.5), (2, 24, .5))
        self.assertEqual(self.review(other_boxes=(corner,)).verdict, "PREDICTED_BLOCK")
        refined = self.review(other_boxes=(corner,), sweep_subdivisions=8)
        self.assertEqual(refined.verdict, "MODEL_ONLY")
        self.assertIsNone(refined.blocked_interval)

    def test_refinement_still_covers_interior_time_and_axis_points(self):
        t, u = .23, .81
        centerline = (30 * u, 4 + u * 25 * t, 0)
        box = EscapeBox("in between", tuple(v - .1 for v in centerline), tuple(v + .1 for v in centerline))
        for divisions in (1, 3, 8, 16):
            with self.subTest(divisions=divisions):
                result = self.review(other_boxes=(box,), sweep_subdivisions=divisions)
                self.assertEqual((result.verdict, result.blocked_by), ("PREDICTED_BLOCK", box.component_id))
                a, b = result.blocked_interval
                self.assertGreaterEqual(a, 0)
                self.assertLessEqual(b, 1)
                self.assertAlmostEqual(b - a, 1 / divisions)

    def test_refuses_invalid_subdivision_budget(self):
        for value in (0, 17, True, 2.0):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "subdivisions"):
                self.review(sweep_subdivisions=value)

    def test_exports_every_time_and_axis_cell_and_one_eye_bound(self):
        n = 4
        cells = self.review(sweep_subdivisions=n).sweep_cells
        self.assertEqual(len(cells), 2 * n * n + 1)
        intervals = [(k / n, (k + 1) / n) for k in range(n)]
        expected = {(part, time, span) for part in (0, 1) for time in intervals for span in intervals}
        self.assertEqual({(cell.part, cell.time_interval, cell.axis_interval) for cell in cells[:-1]}, expected)
        eye = cells[-1]
        self.assertEqual((eye.part, eye.time_interval, eye.axis_interval), ("eye", (0, 1), None))
        self.assertLess(eye.minimum[0], 57)
        self.assertGreater(eye.maximum[0], 63)

    def test_exported_cell_encloses_an_interior_radius(self):
        t, u = .23, .81
        cells = self.review(sweep_subdivisions=4).sweep_cells
        cell, = (c for c in cells if c.part == 0 and c.time_interval[0] < t < c.time_interval[1]
                 and c.axis_interval[0] < u < c.axis_interval[1])
        center = (30 * u, 4 + u * 25 * t, 0)
        for k, value in enumerate(center):
            self.assertLess(cell.minimum[k], value - 5)
            self.assertGreater(cell.maximum[k], value + 5)

    def test_blocked_report_never_exports_partial_plan(self):
        blocker = EscapeBox("eye obstacle", (62.5, 4, 0), (63, 5, 1))
        result = self.review(other_boxes=(blocker,), sweep_subdivisions=4)
        self.assertEqual(result.verdict, "PREDICTED_BLOCK")
        self.assertEqual(result.sweep_cells, ())

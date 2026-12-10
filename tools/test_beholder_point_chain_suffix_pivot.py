import math
import unittest

from beholder_point_chain_suffix_pivot import (
    build_suffix_pivot_sweep_bounds, evaluate_suffix_pivot, plan_suffix_pivot_cylinder_queries,
    review_nominal_suffix_source,
)


class SuffixPivotTests(unittest.TestCase):
    def sweep(self, **overrides):
        fixture = dict(points=tuple((100 * i, 0, 0) for i in range(11)), pivot_index=3,
                       angle_deg=10, length_limits_cm=(100,) * 10,
                       joint_bend_limits_deg=(10, 10), length_roundoff_cm=1e-9,
                       fixture_suffix_free=True, section_radii_cm=(5,) * 10,
                       head_min_from_tip=(-2, -3, -4), head_max_from_tip=(12, 5, 6),
                       padding_cm=.1, subdivisions=2, max_cells=16)
        return build_suffix_pivot_sweep_bounds(**(fixture | overrides))

    def test_sweep_includes_source_and_head_in_every_interval(self):
        cells = self.sweep()
        self.assertEqual([(c.angle_interval_deg, c.part) for c in cells],
                         [(interval, part) for interval in ((0, 5), (5, 10))
                          for part in (*range(3, 10), 'head')])
        self.assertLess(cells[1].minimum[1], -5)
        self.assertGreater(cells[-1].maximum[0], 1012 - 200 * math.sin(math.radians(2.5))**2)

    def test_sweep_covers_interior_pivot_and_translated_head(self):
        cells = self.sweep()
        theta = math.radians(7.5)
        dx, dy = -200 * math.sin(theta / 2)**2, 100 * math.sin(theta)
        witnesses = (
            (cells[8], (300 + 98 * math.cos(theta) - 5 * math.sin(theta),
                        98 * math.sin(theta) + 5 * math.cos(theta), 0)),
            (cells[9], (450 + dx, dy - 5, 0)),
            (cells[-1], (1012 + dx, dy + 5, 6)),
        )
        for cell, point in witnesses:
            with self.subTest(part=cell.part):
                self.assertTrue(all(a < v < b for a, v, b in zip(cell.minimum, point, cell.maximum)))

    def test_sweep_refuses_missing_head_bounds_and_insufficient_budget(self):
        with self.assertRaisesRegex(ValueError, 'whole-head bound'):
            self.sweep(head_max_from_tip=(12, 5, -4))
        with self.assertRaisesRegex(ValueError, 'cell budget'):
            self.sweep(max_cells=15)

    def review_source(self, **overrides):
        fixture = dict(points=tuple((100 * i, 0, 0) for i in range(11)), pivot_index=3,
                       angle_deg=10, length_limits_cm=(100,) * 10,
                       joint_bend_limits_deg=(10, 10), length_roundoff_cm=1e-9,
                       fixture_suffix_free=True, source_radius_cm=5,
                       box_min=(445, -5, -5), box_max=(455, 5, 5), model_guard_cm=.1)
        return review_nominal_suffix_source(**(fixture | overrides))

    def test_nominal_source_exit_and_axial_slack(self):
        review = self.review_source()
        self.assertAlmostEqual(review.contact_exit_angle_deg, math.degrees(math.asin(.1)))
        self.assertAlmostEqual(review.final_gap_cm, 100 * math.sin(math.radians(10)) - 10)
        self.assertAlmostEqual(review.minimum_axial_slack_cm, 500 - 200 * math.sin(math.radians(5))**2 - 455)

    def test_nominal_source_refuses_too_little_final_gap(self):
        for angle in (5, 5.75):
            with self.subTest(angle=angle), self.assertRaisesRegex(ValueError, 'nominal source gap'):
                self.review_source(angle_deg=angle)

    def test_nominal_source_refuses_unmodeled_box_layout(self):
        with self.assertRaisesRegex(ValueError, 'transverse axes'):
            self.review_source(box_max=(455, 6, 5))
        with self.assertRaisesRegex(ValueError, 'axial span'):
            self.review_source(box_min=(445, -5, -5), box_max=(499, 5, 5))

    def plan(self, **overrides):
        fixture = dict(points=tuple((100 * i, 0, 0) for i in range(11)), pivot_index=3,
                       angles_deg=(0, 5, 7.5, 10), length_limits_cm=(100,) * 10,
                       joint_bend_limits_deg=(10, 10), length_roundoff_cm=1e-9, fixture_suffix_free=True)
        return plan_suffix_pivot_cylinder_queries(**(fixture | overrides))

    def test_frozen_query_plan_preserves_distal_rotation(self):
        rows = self.plan()
        self.assertEqual([(s.angle_deg, s.section_index) for s in rows],
                         [(a, i) for a in (0, 5, 7.5, 10) for i in (3, 4, 5)])
        self.assertEqual([s.center_local_cm for s in rows[:3]], [(350, 0, 0), (450, 0, 0), (550, 0, 0)])
        self.assertEqual([s.world_aligned_yaw_delta_deg for s in rows[-3:]], [10, 0, 0])
        shift_y = 100 * math.sin(math.radians(10))
        self.assertAlmostEqual(rows[-3].center_local_cm[1], shift_y / 2)
        self.assertAlmostEqual(rows[-2].center_local_cm[1], shift_y)
        self.assertAlmostEqual(rows[-1].center_local_cm[1], shift_y)

    def test_frozen_query_plan_rejects_invalid_schedule_or_missing_section(self):
        for angles in ((5, 10), (0, 5, 5), (0, 1, 2, 3, 4), (0, 11)):
            with self.subTest(angles=angles), self.assertRaises(ValueError):
                self.plan(angles_deg=angles)
        with self.assertRaisesRegex(ValueError, 'two sections distal'):
            self.plan(pivot_index=8)

    def evaluate(self, **overrides):
        fixture = dict(points=tuple((100 * i, 0, 0) for i in range(11)), pivot_index=4,
                       angle_deg=60, length_limits_cm=(100,) * 10,
                       joint_bend_limits_deg=(60, 60), length_roundoff_cm=1e-9,
                       fixture_suffix_free=True)
        return evaluate_suffix_pivot(**(fixture | overrides))

    def test_fixed_prefix_and_rigid_suffix_at_length_cap(self):
        result = self.evaluate()
        self.assertEqual(result.points[:5], tuple((100 * i, 0, 0) for i in range(5)))
        self.assertAlmostEqual(result.suffix_delta_cm[0], -50)
        self.assertAlmostEqual(result.suffix_delta_cm[1], 50 * math.sqrt(3))
        self.assertAlmostEqual(result.points[-1][0], 950)
        self.assertEqual(result.points[-1][1], result.points[5][1])
        for a, b in zip(result.points, result.points[1:]):
            self.assertAlmostEqual(math.dist(a, b), 100)
        self.assertEqual(result.joint_bends_deg, ((4, 60), (5, 60)))

    def test_zero_angle_returns_original_points(self):
        result = self.evaluate(angle_deg=0, joint_bend_limits_deg=(0, 0), length_roundoff_cm=0)
        self.assertEqual(result.points, tuple((100 * i, 0, 0) for i in range(11)))
        self.assertEqual(result.max_length_residual_cm, 0)

    def test_rejects_each_joint_limit_and_length_limit(self):
        for limits in ((59, 60), (60, 59)):
            with self.subTest(limits=limits), self.assertRaisesRegex(ValueError, 'bend limit'):
                self.evaluate(joint_bend_limits_deg=limits)
        with self.assertRaisesRegex(ValueError, 'length limit'):
            self.evaluate(length_limits_cm=(100,) * 9 + (99,))

    def test_rejects_unconfirmed_free_suffix_and_unsupported_layout(self):
        with self.assertRaisesRegex(ValueError, 'explicitly free'):
            self.evaluate(fixture_suffix_free=False)
        with self.assertRaisesRegex(ValueError, 'straight'):
            self.evaluate(points=((0, 0, 0), (100, 1, 0), (200, 0, 0), (300, 0, 0)),
                          pivot_index=1, length_limits_cm=(100,) * 3)
        with self.assertRaisesRegex(ValueError, 'predecessor'):
            self.evaluate(pivot_index=0)

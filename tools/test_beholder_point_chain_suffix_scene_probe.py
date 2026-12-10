import unittest

from beholder_point_chain_suffix_pivot import build_suffix_pivot_sweep_bounds
from beholder_point_chain_suffix_scene_probe import inspect_suffix_sweep_cells


class SuffixSceneProbeTests(unittest.TestCase):
    def setUp(self):
        self.source = 'Block.Source'
        self.stamp = 'unchanged'
        self.calls = []
        self.cells = build_suffix_pivot_sweep_bounds(
            points=tuple((100 * i, 0, 0) for i in range(11)), pivot_index=3, angle_deg=10,
            length_limits_cm=(100,) * 10, joint_bend_limits_deg=(10, 10), length_roundoff_cm=1e-9,
            fixture_suffix_free=True, section_radii_cm=(5,) * 10, head_min_from_tip=(-2, -3, -4),
            head_max_from_tip=(12, 5, 6), padding_cm=.1, subdivisions=4, max_cells=32,
        )

    def inspect(self, responses, *, drift=False, **overrides):
        def query(center, extent):
            self.calls.append((center, extent))
            if drift:
                self.stamp = 'changed'
            return responses.get(len(self.calls), ())

        options = dict(point_count=11, pivot_index=3, angle_deg=10, subdivisions=4, max_queries=32,
                       source_path=self.source, world_origin=(8000, 8000, 8000),
                       read_scene_stamp=lambda: self.stamp, query=query)
        return inspect_suffix_sweep_cells(self.cells, **(options | overrides))

    def test_full_grid_preserves_source_hit_and_checks_head(self):
        result = self.inspect({2: (self.source,), 10: (self.source,), 18: (self.source,)})
        self.assertEqual(result.status, 'SOURCE_PAIR_UNRESOLVED')
        self.assertEqual(result.calls, 32)
        self.assertEqual([hit[0] for hit in result.hits], [4, 4, 4])
        self.assertGreater(self.calls[-1][0][0], 8960)

    def test_same_actor_sibling_is_not_exempted(self):
        result = self.inspect({2: (self.source, 'Block.Sibling')})
        self.assertEqual((result.status, result.calls), ('PREDICTED_BLOCK', 2))
        self.assertEqual(result.hits[0][2], (self.source, 'Block.Sibling'))

    def test_source_hit_on_head_is_not_exempted(self):
        result = self.inspect({2: (self.source,), 8: (self.source,)})
        self.assertEqual((result.status, result.calls), ('PREDICTED_BLOCK', 8))
        self.assertEqual(result.hits[-1][0], 'head')

    def test_missing_initial_hit_or_drift_stays_unknown(self):
        result = self.inspect({})
        self.assertEqual((result.status, result.calls), ('UNKNOWN', 2))
        self.calls.clear()
        result = self.inspect({}, drift=True)
        self.assertEqual((result.status, result.calls), ('UNKNOWN', 1))

    def test_incomplete_or_over_budget_grid_refused_before_queries(self):
        with self.assertRaisesRegex(ValueError, 'budget'):
            self.inspect({}, max_queries=31)
        self.cells = self.cells[:-1]
        with self.assertRaisesRegex(ValueError, 'Incomplete'):
            self.inspect({})
        self.assertEqual(self.calls, [])

    def all_sections_grid(self):
        self.cells = build_suffix_pivot_sweep_bounds(
            points=tuple((100 * i, 0, 0) for i in range(11)), pivot_index=3, angle_deg=10,
            length_limits_cm=(100,) * 10, joint_bend_limits_deg=(10, 10), length_roundoff_cm=1e-9,
            fixture_suffix_free=True, section_radii_cm=(5,) * 10, head_min_from_tip=(-25, -25, -25),
            head_max_from_tip=(25, 25, 25), padding_cm=.1, subdivisions=4, max_cells=44,
            include_fixed_prefix=True,
        )

    def test_full_assembly_grid_keeps_initial_pair_separate(self):
        self.all_sections_grid()
        self.assertEqual(tuple(c.part for c in self.cells[:11]), (*range(10), 'head'))
        self.assertEqual(self.cells[0].minimum, self.cells[11].minimum)
        self.assertEqual(self.cells[0].maximum, self.cells[11].maximum)
        result = self.inspect({5: (self.source,), 16: (self.source,), 27: (self.source,)},
                              max_queries=44, include_fixed_prefix=True)
        self.assertEqual((result.status, result.calls), ('SOURCE_PAIR_UNRESOLVED', 44))

    def test_full_assembly_grid_stops_on_fixed_prefix_or_eye_hit(self):
        self.all_sections_grid()
        for index in (1, 11):
            with self.subTest(index=index):
                self.calls.clear()
                result = self.inspect({5: (self.source,), index: (self.source,)},
                                      max_queries=44, include_fixed_prefix=True)
                self.assertEqual((result.status, result.calls), ('PREDICTED_BLOCK', index))

    def test_separate_clear_control_requires_all_cells_empty(self):
        self.all_sections_grid()
        result = self.inspect({}, max_queries=44, include_fixed_prefix=True, clear_control=True)
        self.assertEqual((result.status, result.calls, result.hits), ('CLEAR_CONTROL_MATCHED', 44, ()))
        self.calls.clear()
        result = self.inspect({5: (self.source,)}, max_queries=44,
                              include_fixed_prefix=True, clear_control=True)
        self.assertEqual((result.status, result.calls), ('PREDICTED_BLOCK', 5))

    def test_clear_control_refuses_a_partial_assembly_grid(self):
        with self.assertRaisesRegex(ValueError, 'fixture callbacks'):
            self.inspect({}, clear_control=True)
        self.assertEqual(self.calls, [])

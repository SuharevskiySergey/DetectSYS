import unittest
from unittest.mock import patch

from beholder_point_chain_extension_search import _track, prepare_extension_return, search_extension


class ExtensionSearchTests(unittest.TestCase):
    def search(self, preflight, **overrides):
        args = dict(point_count=11, max_section_length_cm=100., goal_x_cm=900.,
                    axial_prefix_cm=200.,
                    lateral_offsets_cm=(30.,), max_preflights=5,
                    preflight=preflight)
        return search_extension(**(args | overrides))

    def test_straight_first_and_no_unneeded_queries(self):
        calls = []
        def preflight(track):
            calls.append(track)
            return True, 0, -1
        result = self.search(preflight)
        self.assertEqual(result.status, 'selected')
        self.assertEqual(calls, [result.track])
        self.assertTrue(all(p[1:] == (0., 0.) for p in result.track.points))

    def test_overlap_tries_multiple_sides_without_changing_goal(self):
        calls = []
        def preflight(track):
            calls.append(track)
            return (True, 0, -1) if any(p[1] < 0. for p in track.points) else (False, 6, 12)
        result = self.search(preflight)
        self.assertEqual(result.status, 'selected')
        self.assertEqual([o for o, _ in result.attempts], [(0., 0.), (30., 0.), (-30., 0.)])
        for track in calls:
            self.assertEqual(track.points[10], (900., 0., 0.))
            self.assertEqual(track.points[-11:], ((0., 0., 0.),)*11)
            self.assertGreater(track.points[-12][0], 0.)
            self.assertEqual(track.points[-12][1:], (0., 0.))

    def test_unconfirmed_clearance_does_not_launch_alternatives(self):
        result = self.search(lambda _: (False, 4, 12))
        self.assertEqual(result.status, 'preflight_unconfirmed')
        self.assertIsNone(result.track)
        self.assertEqual(len(result.attempts), 1)

    def test_budget_and_exhaustion_are_distinct(self):
        blocked = lambda _: (False, 6, 12)
        self.assertEqual(self.search(blocked, max_preflights=1).status, 'budget_exhausted')
        self.assertEqual(self.search(blocked).status, 'candidates_exhausted')

    def test_full_reach_discards_detours_before_querying(self):
        result = self.search(lambda _: (False, 6, 12), goal_x_cm=1000.)
        self.assertEqual(result.status, 'candidates_exhausted')
        self.assertEqual([r for _, r in result.attempts], [(False, 6, 12), None, None, None, None])

    def test_beyond_reach_refuses_before_collision_query(self):
        result = self.search(lambda _: self.fail('queried unreachable target'), goal_x_cm=1000.01)
        self.assertEqual((result.status, result.track, result.attempts), ('distance_unreachable', None, ()))

    def test_rejects_point_count_over_preflight_budget(self):
        with self.assertRaisesRegex(ValueError, 'preflight budget'):
            self.search(lambda _: self.fail('queried oversized route'), point_count=17)

    def test_default_and_explicit_boundary_use_178_degrees(self):
        with patch('beholder_point_chain_extension_search._track', wraps=_track) as observed:
            implicit = self.search(lambda _: (True, 0, -1))
            explicit = self.search(lambda _: (True, 0, -1), max_joint_bend_degrees=178.)
        self.assertEqual(implicit.status, 'selected')
        self.assertEqual(implicit, explicit)
        self.assertEqual([call.args[-1] for call in observed.call_args_list], [178., 178.])

    def test_refuses_above_model_boundary_without_query(self):
        with self.assertRaisesRegex(ValueError, r'\[0, 178\]'):
            self.search(lambda _: self.fail('queried with an invalid bend limit'),
                        max_joint_bend_degrees=178.01)

    def test_return_excludes_untraversed_edge(self):
        route = self.search(lambda _: (True, 0, -1)).track
        n = route.point_count
        result = prepare_extension_return(route, last_verified_pose_index=1,
                                          current_points=route.points[n:2*n])
        self.assertEqual(result.pose_count, 40)
        self.assertEqual(result.points, route.points[n:])

    def test_return_rejects_attempted_cursor_when_pose_did_not_move(self):
        route = self.search(lambda _: (True, 0, -1)).track
        n = route.point_count
        with self.assertRaisesRegex(ValueError, 'verified cursor'):
            prepare_extension_return(route, last_verified_pose_index=0,
                                     current_points=route.points[n:2*n])

    def test_return_from_seated_pose_has_no_steps(self):
        route = self.search(lambda _: (True, 0, -1)).track
        self.assertIsNone(prepare_extension_return(route, last_verified_pose_index=40,
                                                  current_points=route.points[-11:]))

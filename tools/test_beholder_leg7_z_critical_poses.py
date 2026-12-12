import unittest

from beholder_leg7_z_critical_poses import ZCriticalPoseSearch
from beholder_point_chain_blueprint_track import SOCKET_ORIGIN


def pose(head):
    return (SOCKET_ORIGIN, tuple(.5*x for x in head), head)


class ZCriticalPoseTests(unittest.TestCase):
    def setUp(self):
        self.live = pose((50., -20., 0.))
        self.lift = pose((66., -8., 30.))
        self.entry = pose((95., 0., 30.))
        self.goal = pose((120., 0., 0.))
        self.events = []

    def search(self, links=(), **overrides):
        def check_pose(points):
            self.events.append(('static', points))
            return True

        def check_transition(a, b):
            self.events.append(('edge', a, b))
            return (a, b) in links

        def preflight(track, index, reverse):
            self.events.append(('preflight', track, index, reverse))
            return True

        args = dict(current_points=self.live, goal_poses=(self.goal,), critical_poses=(self.lift, self.entry),
                    target_center_cm=self.goal[-1], target_forward=(1., 0., 0.), section_limit_cm=100.,
                    check_pose=check_pose, check_transition=check_transition,
                    preflight=preflight, scene_is_current=lambda: True)
        return ZCriticalPoseSearch(**(args | overrides))

    def complete(self, search):
        for _ in range(100):
            before = len(self.events)
            result = search.advance()
            self.assertLessEqual(len(self.events)-before, 1)
            if result.status != 'searching':
                return result
        self.fail('Search did not terminate within the fixture budget')

    def test_two_critical_poses_attach_to_goal_in_directed_order(self):
        links = ((self.live, self.lift), (self.lift, self.entry), (self.entry, self.goal))
        result = self.complete(self.search(links))
        self.assertEqual(result.status, 'confirmed')
        track = result.route
        self.assertEqual(track.pose_count, 10)
        self.assertEqual(track.points[:3], self.goal)
        self.assertEqual(track.points[9:12], self.entry)
        self.assertEqual(track.points[18:21], self.lift)
        self.assertEqual(track.points[-3:], self.live)
        self.assertEqual(track.points[::3], (SOCKET_ORIGIN,)*10)
        self.assertEqual(self.events[-1], ('preflight', track, 9, True))

    def test_reverse_only_edge_is_not_accepted(self):
        result = self.complete(self.search(((self.goal, self.live),)))
        self.assertEqual((result.status, result.route, result.route_checks), ('unconfirmed', None, 0))

    def test_refused_final_preflight_returns_no_route(self):
        result = self.complete(self.search(((self.live, self.goal),), preflight=lambda *_: False))
        self.assertEqual((result.status, result.route, result.route_checks), ('live_preflight_refused', None, 1))

    def test_scene_change_before_live_preflight_cancels_search(self):
        current = True
        search = self.search(((self.live, self.goal),), scene_is_current=lambda: current)
        for _ in range(4):  # Three stationary checks, then the direct edge.
            self.assertEqual(search.advance().status, 'searching')
        current = False
        result = search.advance()
        self.assertEqual((result.status, result.route, result.route_checks), ('scene_changed', None, 0))

    def test_out_of_range_does_not_query(self):
        result = self.complete(self.search(target_center_cm=(201., 0., 0.)))
        self.assertEqual((result.status, result.route, self.events), ('distance_unreachable', None, []))

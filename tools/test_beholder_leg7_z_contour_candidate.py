import math
import unittest

from beholder_leg7_z_contour_candidate import build_z_contour_candidates, build_z_retarget_candidates
from beholder_point_chain_blueprint_track import SOCKET_ORIGIN


class ZContourCandidateTests(unittest.TestCase):
    def build(self, **changes):
        params = dict(point_count=11, section_limit_cm=100., target_center_cm=(700., 20., 35.),
                      target_forward=(.8, .6, 0.), max_joint_bend_degrees=178.)
        return build_z_contour_candidates(**(params | changes))

    def test_tilted_contour_retains_seat_and_endpoint(self):
        result = self.build()
        self.assertEqual(result.status, 'candidates_ready')
        self.assertTrue(1 <= len(result.tracks) <= 9)
        for track in result.tracks:
            n = track.point_count
            self.assertEqual(track.pose_count, 41)
            self.assertEqual(track.points[-n:], (SOCKET_ORIGIN,)*n)
            self.assertEqual(track.points[::n], (SOCKET_ORIGIN,)*41)
            self.assertEqual(track.points[-n-1][1:], (0., 0.))
            self.assertEqual(track.points[n-1], (700., 20., 35.))
            tail = tuple(b-a for a, b in zip(track.points[n-2], track.points[n-1]))
            self.assertLess(math.dist(tuple(v/math.hypot(*tail) for v in tail), (.8, .6, 0.)), 1e-9)

    def test_distance_and_axis_refusals_are_distinct(self):
        self.assertEqual(self.build(target_center_cm=(1001., 0., 0.)).status, 'distance_unreachable')
        self.assertEqual(self.build(target_forward=(-1., 0., 0.)).status, 'no_outward_guide_window')

    def test_size_uses_runtime_point_count(self):
        result = self.build(point_count=6, target_center_cm=(360., 0., 0.), target_forward=(1., 0., 0.))
        self.assertEqual(result.status, 'candidates_ready')
        self.assertEqual((result.tracks[0].point_count, result.tracks[0].pose_count), (6, 21))
        with self.assertRaisesRegex(ValueError, 'track budget'):
            self.build(point_count=17)


class ZRetargetCandidateTests(unittest.TestCase):
    def propose(self, live, center, forward=(1., 0., 0.)):
        return build_z_retarget_candidates(current_points=live, point_count=11, section_limit_cm=100.,
                                           target_center_cm=center, target_forward=forward,
                                           max_joint_bend_degrees=178.)

    def test_a_to_b_preserves_published_start_without_seating(self):
        seated = (SOCKET_ORIGIN,)*11
        a = self.propose(seated, (680., 0., 0.)).tracks[0].points[:11]
        target = (720., 80., 30.)
        axis = (.8, .6, 0.)
        result = self.propose(a, target, axis)
        self.assertEqual(result.status, 'candidates_ready')
        for track in result.tracks:
            self.assertEqual(track.points[-11:], a)
            self.assertEqual(track.points[10], target)
            self.assertEqual(track.points[::11], (SOCKET_ORIGIN,)*41)
            for i in range(0, len(track.points), 11):
                pose = track.points[i:i+11]
                self.assertNotEqual(pose[-2], pose[-1])
                self.assertTrue(all(math.dist(p, q) <= 100. for p, q in zip(pose, pose[1:])))
            tail = tuple(q-p for p, q in zip(track.points[9], track.points[10]))
            self.assertLess(math.dist(tuple(v/math.hypot(*tail) for v in tail), axis), 1e-9)

    def test_can_plan_from_interrupted_partial_pose(self):
        original = self.propose((SOCKET_ORIGIN,)*11, (720., 0., 0.)).tracks[0]
        live = original.points[30*11:31*11]
        result = self.propose(live, (650., -35., 25.))
        self.assertEqual(result.status, 'candidates_ready')
        self.assertTrue(all(track.points[-11:] == live for track in result.tracks))

    def test_already_at_target_and_unreachable_target_do_not_offer_motion(self):
        center = (680., 0., 0.)
        a = self.propose((SOCKET_ORIGIN,)*11, center).tracks[0].points[:11]
        for goal, status in ((center, 'already_at_target'), ((1001., 0., 0.), 'distance_unreachable')):
            with self.subTest(status=status):
                result = self.propose(a, goal)
                self.assertEqual((result.status, result.tracks), (status, ()))

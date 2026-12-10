import math
import unittest

from beholder_leg7_z_contour_candidate import build_z_contour_candidates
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

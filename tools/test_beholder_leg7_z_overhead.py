import itertools
import math
import unittest

from beholder_leg7_z_overhead import build_z_overhead_candidates
from beholder_point_chain_blueprint_track import SOCKET_ORIGIN


def box(x, y, z):
    return tuple(itertools.product(x, y, z))


class ZOverheadTests(unittest.TestCase):
    def build(self, **changes):
        args = dict(current_points=(SOCKET_ORIGIN,)*11, point_count=11,
                    section_limit_cm=100., target_center_cm=(700., 0., 0.),
                    target_forward=(1., 0., 0.), world_up_local=(0., 0., 1.),
                    obstacle_corners_local=(box((300., 400.), (-30., 30.), (-20., 60.)),),
                    clearance_cm=20., max_joint_bend_degrees=178.)
        return build_z_overhead_candidates(**(args | changes))

    def test_guide_crosses_box_top_and_keeps_final_section(self):
        result = self.build()
        self.assertEqual(result.status, 'candidates_ready')
        for track in result.tracks:
            self.assertEqual((track.pose_count, len(track.points)), (41, 451))
            self.assertEqual(track.points[-11:], (SOCKET_ORIGIN,)*11)
            self.assertEqual(track.points[9:11], ((650., 0., 0.), (700., 0., 0.)))
            self.assertEqual(track.points[::11], (SOCKET_ORIGIN,)*41)
            heads = track.points[10::11]
            across = [p for p in heads if 300. <= p[0] <= 400.]
            self.assertTrue(across)
            self.assertTrue(all(p[2] >= 80.-1.e-9 for p in across))
            for k in range(0, len(track.points), 11):
                pose = track.points[k:k+11]
                self.assertTrue(all(math.dist(a, b) <= 100. for a, b in zip(pose, pose[1:])))

    def test_world_up_is_explicit_in_leg_root_frame(self):
        result = self.build(world_up_local=(0., 1., 0.),
                            obstacle_corners_local=(box((300., 400.), (-20., 60.), (-30., 30.)),))
        self.assertEqual(result.status, 'candidates_ready')
        self.assertTrue(all(max(p[1] for p in track.points[10::11]) >= 80.-1.e-9
                            for track in result.tracks))

    def test_bounds_to_the_side_do_not_force_a_lift(self):
        result = self.build(obstacle_corners_local=(box((300., 400.), (100., 130.), (0., 60.)),))
        self.assertEqual((result.status, result.tracks), ('no_overhead_obstacle', ()))

    def test_obstacle_at_descent_rejects_this_corridor(self):
        result = self.build(obstacle_corners_local=(box((625., 660.), (-30., 30.), (0., 60.)),))
        self.assertEqual((result.status, result.tracks), ('no_overhead_window', ()))

import math
import unittest

from beholder_leg7_z_path_repair import ZPreflight, repair_z_path
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack


class ZPathRepairTests(unittest.TestCase):
    def setUp(self):
        self.n = 11
        self.poses = 41
        poses = [tuple((section*(60-pose), 0., 0.) for section in range(self.n))
                 for pose in range(self.poses)]
        self.seed = BlueprintRetractionTrack(tuple(p for pose in poses for p in pose), self.n, self.poses)
        self.live = poses[-1]

    def search(self, oracle, budget=48):
        return repair_z_path(self.seed, current_points=self.live, section_limit_cm=100.,
                             preflight=oracle, max_trials=budget)

    def test_repairs_two_rejected_edges_and_keeps_both_poses_exact(self):
        calls = []

        def oracle(track, index, reverse):
            self.assertEqual((index, reverse), (self.poses-1, True))
            self.assertEqual(track.points[-self.n:], self.live)
            self.assertEqual(track.points[:self.n], self.seed.points[:self.n])
            self.assertEqual(track.points[::self.n], ((0., 0., 0.),)*self.poses)
            for i in range(0, len(track.points), self.n):
                pose = track.points[i:i+self.n]
                self.assertTrue(all(math.dist(a, b) <= 100. for a, b in zip(pose, pose[1:])))
            for edge in (28, 12):
                if min(track.points[(i+1)*self.n-1][1] for i in (edge, edge-1)) < 10.:
                    calls.append(edge)
                    return ZPreflight(False, 6, edge, -1)
            calls.append(None)
            return ZPreflight(True, 0, -1)

        result = self.search(oracle)
        self.assertEqual(calls, [28, 12, None])
        self.assertEqual((result.status, result.trials, result.preflights), ('confirmed', 3, 3))
        self.assertIsNotNone(result.track)

    def test_unconfirmed_clearance_exhausts_budget_without_returning_a_track(self):
        blocked = ZPreflight(False, 4, 12)
        result = self.search(lambda *_: blocked, budget=5)
        self.assertEqual((result.status, result.track, result.trials), ('budget_exhausted', None, 5))
        self.assertEqual(result.best_rejection, blocked)

    def test_live_start_mismatch_rejected_before_oracle(self):
        with self.assertRaisesRegex(ValueError, 'exact live pose'):
            repair_z_path(self.seed, current_points=self.seed.points[:self.n], section_limit_cm=100.,
                          preflight=lambda *_: self.fail('must not query'))

    def test_out_of_reach_uses_3d_root_distance_and_skips_preflight(self):
        points = self.seed.points[:10] + ((720., 720., 0.),) + self.seed.points[11:]
        seed = BlueprintRetractionTrack(points, self.n, self.poses)
        result = repair_z_path(seed, current_points=self.live, section_limit_cm=100.,
                               preflight=lambda *_: self.fail('must not query'))
        self.assertEqual((result.status, result.track, result.trials, result.preflights),
                         ('distance_unreachable', None, 0, 0))

    def test_goal_at_exact_reach_continues_to_preflight(self):
        goal = tuple((100.*j, 0., 0.) for j in range(self.n))
        seed = BlueprintRetractionTrack(goal+self.live, self.n, 2)
        reply = ZPreflight(False, 6, 1)
        result = repair_z_path(seed, current_points=self.live, section_limit_cm=100.,
                               preflight=lambda *_: reply, max_trials=1)
        self.assertEqual((result.status, result.track, result.preflights, result.best_rejection),
                         ('budget_exhausted', None, 1, reply))

    def test_invalid_admission_stops_without_searching(self):
        result = self.search(lambda *_: ZPreflight(False, 2, -1))
        self.assertEqual((result.status, result.track, result.preflights), ('preflight_refused', None, 1))

    def test_already_clear_seed_does_not_generate_variants(self):
        result = self.search(lambda *_: ZPreflight(True, 0, -1))
        self.assertEqual((result.status, result.track, result.trials), ('confirmed', self.seed, 1))

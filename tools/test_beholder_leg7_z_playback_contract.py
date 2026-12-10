import unittest

from beholder_leg7_input_admission import AdmittedLeg7InputRoute
from beholder_leg7_z_playback_contract import ZPlayback
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack


class ZPlaybackTests(unittest.TestCase):
    def setUp(self):
        o = (0., 0., 0.)
        points = (o, (20., 0., 0.), o, (10., 0., 0.), o, o)
        self.start = ZPlayback.start(AdmittedLeg7InputRoute(BlueprintRetractionTrack(points, 2, 3), 2, 178.))

    def test_stale_pose_does_not_issue_a_request(self):
        stale, index = self.start.request_step(self.start.points_at(1), context_unchanged=True)
        self.assertEqual((stale.status, stale.cursor, index), ('stale_context', 2, None))

    def test_blocked_step_holds_while_changed_pose_is_unverified(self):
        for points, status in ((self.start.points_at(2), 'blocked'),
                               (self.start.points_at(1), 'unverified_step')):
            state = self.start.observe_step((False, 2), points)
            self.assertEqual((state.status, state.cursor), (status, 2))
            self.assertIsNone(state.request_step(points, context_unchanged=True)[1])

    def test_last_step_requires_matching_contour(self):
        state = self.start.observe_step((True, 1), self.start.points_at(1))
        self.assertEqual(state.request_step(state.points_at(1), context_unchanged=True)[1], 1)
        for matches, status in ((True, 'reached'), (False, 'endpoint_mismatch')):
            end = state.observe_step((True, 0), state.points_at(0), endpoint_matches=matches)
            self.assertEqual((end.status, end.cursor), (status, 0))

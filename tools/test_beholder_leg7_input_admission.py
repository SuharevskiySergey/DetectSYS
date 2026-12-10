import unittest

from beholder_leg7_input_admission import admit_leg7_input_route
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, SOCKET_ORIGIN


class Leg7InputAdmissionTests(unittest.TestCase):
    seated = (SOCKET_ORIGIN,) * 3
    track = BlueprintRetractionTrack((SOCKET_ORIGIN, (40., 0., 0.), (80., 0., 0.)) + seated, 3, 2)

    def admit(self, preflight, **overrides):
        params = dict(current_points=self.seated, runtime_point_count=3,
                      max_joint_bend_degrees=178., preflight=preflight)
        return admit_leg7_input_route(self.track, **(params | overrides))

    def test_asks_once_to_preflight_from_the_seated_index(self):
        calls = []

        def preflight(*args):
            calls.append(args)
            return True, 0, -1

        result = self.admit(preflight)
        self.assertEqual(calls, [(self.track, 1, True, 178.)])
        self.assertEqual(result.track, self.track)
        self.assertEqual(result.seated_index, 1)

    def test_rejects_pose_mismatch_or_invalid_bend_before_preflight(self):
        def unexpected(*_):
            self.fail('Preflight must not run')

        with self.assertRaisesRegex(ValueError, 'verified cursor'):
            self.admit(unexpected, current_points=self.track.points[:3])
        with self.assertRaisesRegex(ValueError, 'point count'):
            self.admit(unexpected, runtime_point_count=4)
        with self.assertRaisesRegex(ValueError, '178'):
            self.admit(unexpected, max_joint_bend_degrees=180.)

    def test_blocked_unknown_and_noncanonical_replies_admit_nothing(self):
        for reply in ((False, 6, 1), (False, 4, 1), (1, 0, -1), (True, 0, 0), None):
            with self.subTest(reply=reply):
                self.assertIsNone(self.admit(lambda *_: reply))

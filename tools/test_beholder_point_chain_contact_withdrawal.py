"""Manual withdrawal dispatch tests with a fake preflight and no Unreal calls."""

import unittest
from unittest.mock import patch

from beholder_point_chain_blueprint_track import BlueprintRetractionTrack
from beholder_point_chain_contact_policy import ContactDecision, ContactEvidence, SupportState
from beholder_point_chain_unreal_retraction import _ManualBlueprintRetractionRun
from beholder_point_chain_unreal_track import UnrealDirectedRetractionPreflight


class ContactWithdrawalTests(unittest.TestCase):
    def setUp(self):
        track = BlueprintRetractionTrack(((0, 0, 0), (100, 0, 0), (0, 0, 0), (75, 0, 0)), 2, 2)
        self.run = _ManualBlueprintRetractionRun(object(), object(), track, (), 20.0)
        step = patch("beholder_point_chain_unreal_retraction.step_unreal_blueprint_retraction_track",
                     return_value=(True, 1))
        self.step = step.start()
        self.addCleanup(step.stop)
        self.assertEqual(self.run.step(reverse=False), (True, 1))
        self.step.reset_mock()
        probe = patch("beholder_point_chain_unreal_retraction.preflight_unreal_blueprint_retraction_track")
        self.probe = probe.start()
        self.addCleanup(probe.stop)

    def tearDown(self):
        self.step.assert_not_called()

    def review(self, contact=ContactEvidence.EXTERNAL_SECTION, support=SupportState.FREE, enabled=True):
        return self.run.review_contact_withdrawal(contact, support, recoil_enabled=enabled)

    def test_contact_without_eligible_reaction_issues_no_query(self):
        for contact, support, enabled, expected in (
            (ContactEvidence.NONE, SupportState.FREE, True, ContactDecision.NO_RECOIL_REQUEST),
            (ContactEvidence.HEAD_ONLY, SupportState.FREE, True, ContactDecision.NO_RECOIL_REQUEST),
            (ContactEvidence.PREDICTED_BLOCK, SupportState.FREE, True, ContactDecision.HOLD),
            (ContactEvidence.UNKNOWN, SupportState.FREE, True, ContactDecision.HOLD),
            (ContactEvidence.EXTERNAL_SECTION, SupportState.UNKNOWN, True, ContactDecision.HOLD),
            (ContactEvidence.EXTERNAL_SECTION, SupportState.FREE, False, ContactDecision.HOLD),
        ):
            with self.subTest(contact=contact, support=support, enabled=enabled):
                self.assertEqual(self.review(contact, support, enabled), (expected, None))
        self.probe.assert_not_called()
        self.assertEqual(self.run.pose_index, 1)

    def test_at_initial_cursor_there_is_no_return_path_to_query(self):
        track = BlueprintRetractionTrack(((0, 0, 0), (100, 0, 0)), 2, 1)
        run = _ManualBlueprintRetractionRun(object(), object(), track, (), 20.0)
        self.assertEqual(run.review_contact_withdrawal(ContactEvidence.EXTERNAL_SECTION,
                                                      SupportState.FREE, recoil_enabled=True),
                         (ContactDecision.HOLD, None))
        self.probe.assert_not_called()

    def test_free_leg_with_clear_path_only_offers_withdrawal(self):
        passed = UnrealDirectedRetractionPreflight("passed", 0, -1)
        self.probe.return_value = passed
        self.assertEqual(self.review(), (ContactDecision.OFFER_GUARDED_WITHDRAWAL, passed))
        self.probe.assert_called_once()
        self.assertEqual(self.probe.call_args.args[3], 1)
        self.assertIs(self.probe.call_args.kwargs["reverse"], True)
        self.assertEqual(self.run.pose_index, 1)
        self.assertTrue(self.run.valid)

    def test_load_bearing_leg_only_requests_transfer(self):
        passed = UnrealDirectedRetractionPreflight("passed", 0, -1)
        self.probe.return_value = passed
        self.assertEqual(self.review(support=SupportState.LOAD_BEARING),
                         (ContactDecision.REQUEST_LOAD_TRANSFER, passed))
        self.probe.assert_called_once()
        self.assertEqual(self.run.pose_index, 1)

    def test_blocked_or_unconfirmed_return_holds_position(self):
        for stage in (4, 6):
            with self.subTest(stage=stage):
                blocked = UnrealDirectedRetractionPreflight("rejected", stage, 1)
                self.probe.return_value = blocked
                self.assertEqual(self.review(), (ContactDecision.HOLD, blocked))
                self.assertEqual(self.run.pose_index, 1)
                self.assertTrue(self.run.valid)

    def test_query_exception_invalidates_run_without_retry(self):
        self.probe.side_effect = RuntimeError("stale pose")
        with self.assertRaisesRegex(RuntimeError, "stale pose"):
            self.review()
        self.assertFalse(self.run.valid)
        self.assertEqual(self.run.pose_index, 1)
        with self.assertRaisesRegex(RuntimeError, "busy or invalid"):
            self.review()
        self.probe.assert_called_once()

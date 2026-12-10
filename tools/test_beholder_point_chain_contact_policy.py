"""Standalone tests for the prototype contact decisions; no Unreal calls."""

from itertools import permutations, product
import unittest

from beholder_point_chain_contact_policy import (
    ConfirmedContact, ContactDecision, ContactEvidence, SupportState, WithdrawalClearance,
    decide_contact_response, summarize_contact_evidence,
)


class ContactPolicyTests(unittest.TestCase):
    def test_no_contact_or_head_only_never_requests_recoil(self):
        for contact, support, clearance, enabled in product(
            (ContactEvidence.NONE, ContactEvidence.HEAD_ONLY), SupportState, WithdrawalClearance, (False, True),
        ):
            with self.subTest(contact=contact, support=support, clearance=clearance, enabled=enabled):
                self.assertIs(decide_contact_response(contact, support, clearance, recoil_enabled=enabled),
                              ContactDecision.NO_RECOIL_REQUEST)

    def test_predicted_or_unknown_contact_holds_even_if_withdrawal_is_clear(self):
        for contact, support, clearance, enabled in product(
            (ContactEvidence.PREDICTED_BLOCK, ContactEvidence.UNKNOWN), SupportState, WithdrawalClearance,
            (False, True),
        ):
            with self.subTest(contact=contact, support=support, clearance=clearance, enabled=enabled):
                self.assertIs(decide_contact_response(contact, support, clearance, recoil_enabled=enabled),
                              ContactDecision.HOLD)

    def test_disabled_recoil_holds_for_confirmed_section_contact(self):
        for support, clearance in product(SupportState, WithdrawalClearance):
            with self.subTest(support=support, clearance=clearance):
                self.assertIs(decide_contact_response(ContactEvidence.EXTERNAL_SECTION, support, clearance,
                                                      recoil_enabled=False), ContactDecision.HOLD)

    def test_uncertain_support_or_nonclear_withdrawal_holds(self):
        for support, clearance in product(SupportState, WithdrawalClearance):
            if support is not SupportState.UNKNOWN and clearance is WithdrawalClearance.CLEAR:
                continue
            with self.subTest(support=support, clearance=clearance):
                self.assertIs(decide_contact_response(ContactEvidence.EXTERNAL_SECTION, support, clearance,
                                                      recoil_enabled=True), ContactDecision.HOLD)

    def test_load_transfer_request_alone_cannot_authorize_withdrawal(self):
        args = (ContactEvidence.EXTERNAL_SECTION, SupportState.LOAD_BEARING, WithdrawalClearance.CLEAR)
        for _ in range(2):
            self.assertIs(decide_contact_response(*args, recoil_enabled=True), ContactDecision.REQUEST_LOAD_TRANSFER)
        self.assertIs(decide_contact_response(args[0], SupportState.FREE, args[2], recoil_enabled=True),
                      ContactDecision.OFFER_GUARDED_WITHDRAWAL)

    def test_requires_typed_observations(self):
        args = (ContactEvidence.EXTERNAL_SECTION, SupportState.FREE, WithdrawalClearance.CLEAR)
        with self.assertRaises(ValueError):
            decide_contact_response(*args, recoil_enabled=1)
        for i, invalid in enumerate(("EXTERNAL_SECTION", None, True)):
            with self.subTest(index=i), self.assertRaises(ValueError):
                decide_contact_response(*args[:i], invalid, *args[i + 1:], recoil_enabled=True)


class ContactEvidenceTests(unittest.TestCase):
    def test_empty_or_own_contacts_do_not_count_as_external(self):
        for contacts in ((), [ConfirmedContact.OWN_ASSEMBLY]):
            with self.subTest(contacts=contacts):
                self.assertIs(summarize_contact_evidence(contacts, complete=True, predicted_block=False),
                              ContactEvidence.NONE)

    def test_head_contact_and_prediction_stay_distinct(self):
        contacts = (ConfirmedContact.EXTERNAL_HEAD, ConfirmedContact.OWN_ASSEMBLY)
        for predicted, expected in ((False, ContactEvidence.HEAD_ONLY), (True, ContactEvidence.PREDICTED_BLOCK)):
            with self.subTest(predicted=predicted):
                self.assertIs(summarize_contact_evidence(contacts, complete=True, predicted_block=predicted), expected)

    def test_confirmed_section_contact_is_not_masked_by_head_or_prediction(self):
        for contacts, predicted in product(permutations(ConfirmedContact), (False, True)):
            with self.subTest(contacts=contacts, predicted=predicted):
                self.assertIs(summarize_contact_evidence(contacts, complete=True, predicted_block=predicted),
                              ContactEvidence.EXTERNAL_SECTION)

    def test_incomplete_snapshot_is_unknown_even_with_a_reported_contact(self):
        for contacts, predicted in product(((), tuple(ConfirmedContact)), (False, True)):
            with self.subTest(contacts=contacts, predicted=predicted):
                self.assertIs(summarize_contact_evidence(contacts, complete=False, predicted_block=predicted),
                              ContactEvidence.UNKNOWN)

    def test_prediction_cannot_be_passed_as_confirmed_contact(self):
        for contacts, complete, predicted in (
            ((ContactEvidence.PREDICTED_BLOCK,), True, False),
            (("EXTERNAL_SECTION",), True, False),
            (None, True, False),
            ((), 1, False),
            ((), True, 0),
        ):
            with self.subTest(contacts=contacts, complete=complete, predicted=predicted), self.assertRaises(ValueError):
                summarize_contact_evidence(contacts, complete=complete, predicted_block=predicted)

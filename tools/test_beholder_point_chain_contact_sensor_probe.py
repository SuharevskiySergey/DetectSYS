"""Synthetic classification checks for the isolated contact sensor fixture."""

import unittest

from beholder_point_chain_contact_policy import ContactEvidence
from beholder_point_chain_contact_sensor_probe import _fixture_contact_evidence


class ContactSensorFixtureEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.external, self.own, self.unexpected = object(), object(), object()

    def evidence(self, overlaps):
        return _fixture_contact_evidence(overlaps, self.external, self.own)

    def test_clear_and_own_only_are_not_external_contacts(self):
        for overlaps in ((), (self.own,)):
            with self.subTest(overlaps=overlaps):
                self.assertIs(self.evidence(overlaps), ContactEvidence.NONE)

    def test_same_owner_hit_does_not_mask_external_hit(self):
        for overlaps in ((self.external,), (self.own, self.external), (self.external, self.own)):
            with self.subTest(overlaps=overlaps):
                self.assertIs(self.evidence(overlaps), ContactEvidence.EXTERNAL_SECTION)

    def test_unexpected_component_makes_fixture_evidence_incomplete(self):
        for overlaps in ((self.unexpected,), (self.external, self.unexpected)):
            with self.subTest(overlaps=overlaps):
                self.assertIs(self.evidence(overlaps), ContactEvidence.UNKNOWN)

    def test_external_only_fixture_does_not_assume_ownership(self):
        self.assertIs(_fixture_contact_evidence((self.own,), self.external), ContactEvidence.UNKNOWN)

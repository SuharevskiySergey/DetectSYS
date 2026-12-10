import unittest

from beholder_point_chain_contact_policy import ContactEvidence
from beholder_point_chain_section_contacts import (
    SectionContactFrame,
    SectionContactSource,
    collect_section_contacts,
)


class SectionContactCollectionTests(unittest.TestCase):
    def setUp(self):
        self.frame = SectionContactFrame("pose-a", (
            SectionContactSource("sensor-a", 40, True),
            SectionContactSource("sensor-zero", 0, True),
            SectionContactSource("sensor-b", 20, True),
        ))
        self.calls = []

    def collect(self, answers, read_frame=None):
        def query(source):
            self.calls.append(source.path)
            return answers[source.path]

        return collect_section_contacts(
            point_count=4, read_frame=read_frame or (lambda: self.frame), query=query,
            own_paths=("sensor-a", "sensor-zero", "sensor-b", "rim"), external_paths=("cube",),
        )

    def test_skips_exact_zero_and_preserves_section_indices(self):
        report = self.collect({"sensor-a": (), "sensor-b": ("cube",)})
        self.assertEqual(self.calls, ["sensor-a", "sensor-b"])
        self.assertEqual([r.index for r in report.rows], [0, 1, 2])
        self.assertTrue(report.rows[1].skipped_zero)
        self.assertIs(report.section_evidence, ContactEvidence.EXTERNAL_SECTION)

    def test_own_only_is_not_external(self):
        report = self.collect({"sensor-a": ("rim",), "sensor-b": ()})
        self.assertEqual(report.rows[0].component_paths, ("rim",))
        self.assertIs(report.section_evidence, ContactEvidence.NONE)

    def test_missing_or_unready_source_stops_before_queries(self):
        for sources in (self.frame.sources[:-1], self.frame.sources[:-1] + (
            SectionContactSource("sensor-b", 20, False),
        )):
            with self.subTest(sources=sources):
                report = self.collect({}, lambda: SectionContactFrame("pose-a", sources))
                self.assertEqual(self.calls, [])
                self.assertIs(report.section_evidence, ContactEvidence.UNKNOWN)

    def test_partial_positive_is_not_reported_as_confirmed(self):
        for bad_result in (("unidentified",), None, ("sensor-b",)):
            with self.subTest(bad_result=bad_result):
                report = self.collect({"sensor-a": ("cube",), "sensor-b": bad_result})
                self.assertEqual(report.rows[0].component_paths, ("cube",))
                self.assertIs(report.section_evidence, ContactEvidence.UNKNOWN)

    def test_pose_change_during_query_stops_collection(self):
        changed = SectionContactFrame("pose-b", self.frame.sources)
        report = self.collect({"sensor-a": ("cube",)}, lambda: changed if self.calls else self.frame)
        self.assertEqual(self.calls, ["sensor-a"])
        self.assertIs(report.section_evidence, ContactEvidence.UNKNOWN)

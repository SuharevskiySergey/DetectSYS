"""Synthetic ledger ordering regressions; no Unreal calls or native captures."""
import unittest

from beholder_dogleg_job import prepare_job
from beholder_dogleg_pose_receipt import CaptureStamp, PoseReceiptLedger
from beholder_dogleg_sample_adapter import DoglegSamplePipeline
from test_beholder_dogleg_contracts import evidence, result_for


class PoseReceiptOrderTests(unittest.TestCase):
    def setUp(self):
        self.job = prepare_job(extension=0.59999, half_duration=2)
        self.assertGreater(len(self.job.segments), 2, 'Fixture needs a clamp stop')
        self.reset_ledger()

    def reset_ledger(self):
        self.pipeline = DoglegSamplePipeline(self.job)
        self.ledger = PoseReceiptLedger(self.pipeline, evidence(self.job, CaptureStamp(0, 0, 0)))
        self.last_sample = None
        self.application = self.probe = self.capture = 0

    def calculate(self, index, elapsed):
        request = self.pipeline.begin_sample(index, elapsed)
        return self.pipeline.accept_sample(request.request_id, result_for(self.job, index, elapsed))

    def before(self):
        self.capture += 1
        return evidence(self.job, CaptureStamp(self.application, self.probe, self.capture), self.last_sample)

    def confirm(self, index, elapsed):
        sample = self.calculate(index, elapsed)
        proposal = self.ledger.propose(self.before())
        self.application += 1
        self.probe += 1
        self.capture += 1
        after = evidence(self.job, CaptureStamp(self.application, self.probe, self.capture), sample)
        receipt = self.ledger.confirm(proposal.transaction_id, after)
        self.assertEqual(receipt['sampleId'], sample.sample_id)
        self.assertTrue(receipt['suppliedPoseEvidenceCompared'])
        for flag in ('actualPoseConfirmed', 'runtimeReady', 'motionAuthorized'):
            self.assertIs(receipt[flag], False)
        self.assertIsNone(self.ledger.pending_proposal)
        self.last_sample = sample

    def confirm_segments_before(self, stop):
        for index in range(stop):
            self.confirm(index, 0)
            self.confirm(index, self.job.segments[index].duration_seconds)

    def assert_order_rejected(self, message):
        # The calculator successfully visited every boundary. Only receipts
        # skipped a boundary, so rejection must come from the ledger itself.
        self.assertEqual(self.pipeline.state, 'idle')
        self.assertIsNotNone(self.pipeline.numeric_sample)
        with self.assertRaisesRegex(ValueError, message):
            self.ledger.propose(self.before())
        reason = self.ledger.held_reason
        self.assertTrue(reason)
        self.assertEqual(self.pipeline.state, 'held')
        self.assertIsNone(self.pipeline.numeric_sample)
        self.assertIsNone(self.ledger.pending_proposal)
        with self.assertRaises(ValueError):
            self.ledger.propose(self.before())
        self.assertEqual(self.ledger.held_reason, reason)

    def test_full_cycle_confirms_both_sides_of_every_boundary(self):
        for index, segment in enumerate(self.job.segments):
            for elapsed in (0, segment.duration_seconds/2, segment.duration_seconds):
                self.confirm(index, elapsed)
        self.assertEqual(self.last_sample.phase, 0)
        self.assertEqual(self.application, 3*len(self.job.segments))
        self.assertIsNone(self.ledger.held_reason)

    def test_calculated_end_without_receipt_cannot_cross_boundary(self):
        for boundary in range(1, len(self.job.segments)):
            with self.subTest(boundary=boundary):
                self.reset_ledger()
                self.confirm_segments_before(boundary-1)
                self.confirm(boundary-1, 0)
                self.calculate(boundary-1, self.job.segments[boundary-1].duration_seconds)
                self.calculate(boundary, 0)
                self.assert_order_rejected('receipts on both sides')

    def test_calculated_start_without_receipt_cannot_enter_segment_interior(self):
        for boundary in range(1, len(self.job.segments)):
            with self.subTest(boundary=boundary):
                self.reset_ledger()
                self.confirm_segments_before(boundary)
                self.calculate(boundary, 0)
                self.calculate(boundary, self.job.segments[boundary].duration_seconds/2)
                self.assert_order_rejected('receipts on both sides')

    def test_calculated_whole_segment_cannot_replace_its_receipts(self):
        self.confirm_segments_before(1)
        self.calculate(1, 0)
        self.calculate(1, self.job.segments[1].duration_seconds)
        self.calculate(2, 0)
        self.assert_order_rejected('Skipping or reversing pose receipt segments')


if __name__ == '__main__':
    unittest.main()

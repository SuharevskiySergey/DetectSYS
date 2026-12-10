"""Synthetic checks of the section-orientation metric; no Unreal calls."""

from dataclasses import replace
import math
import unittest

from beholder_point_chain import SectionFrame
from beholder_point_chain_frame_diagnostic import (
    SectionOrientationSnapshot, compare_returned_section_orientations,
)


class SectionOrientationDiagnosticTests(unittest.TestCase):
    def setUp(self):
        frame = SectionFrame((1, 0, 0), (0, 1, 0))
        self.before = SectionOrientationSnapshot(
            object(), object(), (object(), object()),
            ((0, 0, 0), (1, 0, 0), (2, 0, 0)), (frame, frame),
        )

    def test_identical_frames_report_zero(self):
        self.assertEqual(compare_returned_section_orientations(self.before, self.before), (0.0, 0.0))

    def test_reports_roll_even_when_both_longitudinal_axes_are_unchanged(self):
        first = SectionFrame((1, 0, 0), (0, 0, 1))
        second = SectionFrame((1, 0, 0), (0, -1, 0))
        after = replace(self.before, frames=(first, second))
        angles = compare_returned_section_orientations(self.before, after)
        self.assertAlmostEqual(angles[0], 90.0, delta=1e-12)
        self.assertAlmostEqual(angles[1], 180.0, delta=3e-6)

    def test_preserves_small_nonzero_rotation(self):
        angle = 1e-7
        radians = math.radians(angle)
        frame = SectionFrame((math.cos(radians), math.sin(radians), 0),
                             (-math.sin(radians), math.cos(radians), 0))
        after = replace(self.before, frames=(self.before.frames[0], frame))
        first, second = compare_returned_section_orientations(self.before, after)
        self.assertEqual(first, 0.0)
        self.assertAlmostEqual(second, angle, delta=1e-14)

    def test_refuses_different_pose_or_section_order(self):
        for after in (
            replace(self.before, points=((0, 0, 0), (1, 0, 0), (3, 0, 0))),
            replace(self.before, sections=self.before.sections[::-1]),
        ):
            with self.subTest(after=after), self.assertRaisesRegex(ValueError, "same leg, sections"):
                compare_returned_section_orientations(self.before, after)

    def test_refuses_different_ownership_or_incomplete_frame_readback(self):
        for after in (
            replace(self.before, leg=object()),
            replace(self.before, world=object()),
            replace(self.before, frames=self.before.frames[:1]),
        ):
            with self.subTest(after=after), self.assertRaisesRegex(ValueError, "same leg, sections"):
                compare_returned_section_orientations(self.before, after)

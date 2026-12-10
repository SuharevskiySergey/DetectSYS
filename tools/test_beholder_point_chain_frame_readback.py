"""Standalone cases for the Unreal-to-planner frame boundary; no Unreal calls."""

import math
import unittest

from beholder_point_chain import SectionFrame
from beholder_point_chain_unreal_track import _section_frame_from_readback


class SectionFrameReadbackTests(unittest.TestCase):
    def test_small_readback_residual_preserves_transverse_sign(self):
        frame = _section_frame_from_readback(0, (1.0 + 2e-8, 0, 0), (3e-8, -1.0 + 4e-8, 0))
        self.assertEqual(frame, SectionFrame((1, 0, 0), (0, -1, 0)))
        self.assertEqual(frame.binormal, (0, 0, -1))

    def test_larger_length_error_reports_section_index(self):
        with self.assertRaisesRegex(ValueError, r"Section 4: .*length"):
            _section_frame_from_readback(4, (1.001, 0, 0), (0, 1, 0))

    def test_unit_but_nonperpendicular_axes_are_rejected(self):
        skew = 1e-4
        with self.assertRaisesRegex(ValueError, r"Section 7: .*dot="):
            _section_frame_from_readback(7, (1, 0, 0), (skew, math.sqrt(1 - skew**2), 0))

    def test_zero_or_nonfinite_axes_are_not_repaired(self):
        for axis in ((0, 0, 0), (math.nan, 0, 0)):
            with self.subTest(axis=axis), self.assertRaises(ValueError):
                _section_frame_from_readback(0, axis, (0, 1, 0))

    def test_strict_frame_constructor_still_refuses_unadapted_drift(self):
        with self.assertRaises(ValueError):
            SectionFrame((1.0 + 2e-8, 0, 0), (0, 1, 0))

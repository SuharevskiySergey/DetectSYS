"""Prepared standalone point-chain cases; NOT executed under current scope."""

from dataclasses import FrozenInstanceError
import unittest

from beholder_point_chain import (
    ChainDimensions, SectionFrame, create_oriented_chain, propose_oriented_chain,
)


class PointChainTests(unittest.TestCase):
    def assertVectorNear(self, actual, expected):
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b, places=11)

    def frame(self):
        return SectionFrame((1, 0, 0), (0, 1, 0))

    def create(self, points, maximum=10):
        n = len(points)
        return create_oriented_chain(
            ChainDimensions(maximum, (2,) * (n - 1), point_count=n), points,
            initial_frames=(self.frame(),) * (n - 1),
        )

    def test_creation_count_and_default(self):
        self.assertEqual(ChainDimensions(10, (2,) * 10).point_count, 11)
        chain = self.create(((0, 0, 0), (1, 0, 0)))
        self.assertEqual(len(chain.layout.sections), 1)
        with self.assertRaises(FrozenInstanceError):
            chain.layout.dimensions.point_count = 3
        with self.assertRaises(ValueError):
            propose_oriented_chain(chain, ((0, 0, 0), (1, 0, 0), (2, 0, 0)))

    def test_inclusive_limits_and_constant_diameter(self):
        chain = self.create(((0, 0, 0), (10, 0, 0)))
        self.assertEqual(chain.layout.sections[0].length_cm, 10)
        shorter = propose_oriented_chain(chain, ((0, 0, 0), (2, 0, 0)))
        section = shorter.layout.sections[0]
        self.assertEqual(section.length_cm, 2)
        self.assertEqual(section.diameter_cm, 2)
        self.assertEqual(section.center, (1, 0, 0))
        self.assertIs(shorter.layout.dimensions, chain.layout.dimensions)

    def test_overlength_refuses_without_changing_previous(self):
        chain = self.create(((0, 0, 0), (1, 0, 0), (2, 0, 0)))
        with self.assertRaises(ValueError):
            propose_oriented_chain(chain, ((0, 0, 0), (0, 1, 0), (0, 12, 0)))
        self.assertEqual(chain.layout.points, ((0, 0, 0), (1, 0, 0), (2, 0, 0)))
        self.assertEqual(chain.frames, (self.frame(), self.frame()))

    def test_initial_zero_retains_explicit_full_frame(self):
        frame = SectionFrame((0, 0, 1), (0, -1, 0))
        chain = create_oriented_chain(
            ChainDimensions(10, (2,), point_count=2), ((3, 4, 5), (3, 4, 5)),
            initial_frames=(frame,),
        )
        self.assertIs(chain.frames[0], frame)
        self.assertEqual(chain.layout.sections[0].length_cm, 0)
        self.assertFalse(chain.layout.sections[0].visible)
        self.assertEqual(chain.head_position, (3, 4, 5))
        self.assertIs(chain.head_mount_frame, frame)

    def test_swing_then_zero_retains_roll(self):
        chain = self.create(((0, 0, 0), (1, 0, 0)))
        bent = propose_oriented_chain(chain, ((0, 0, 0), (0, 1, 0)))
        self.assertVectorNear(bent.frames[0].axis, (0, 1, 0))
        self.assertVectorNear(bent.frames[0].transverse, (-1, 0, 0))
        self.assertVectorNear(bent.frames[0].binormal, (0, 0, 1))
        closed = propose_oriented_chain(bent, ((0, 0, 0), (0, 0, 0)))
        self.assertIs(closed.frames[0], bent.frames[0])
        self.assertFalse(closed.layout.sections[0].visible)

    def test_antiparallel_jump_refuses(self):
        chain = self.create(((0, 0, 0), (1, 0, 0)))
        with self.assertRaises(ValueError):
            propose_oriented_chain(chain, ((0, 0, 0), (-1, 0, 0)))
        self.assertEqual(chain.frames[0], self.frame())

    def test_explicit_frame_and_finite_inputs_required(self):
        for axis, transverse in (((0, 0, 0), (0, 1, 0)),
                                 ((1, 0, 0), (1, 0, 0)),
                                 ((1, 0, 0), (0, float('nan'), 0))):
            with self.assertRaises(ValueError):
                SectionFrame(axis, transverse)
        with self.assertRaises(ValueError):
            self.create(((0, 0, 0), (float('inf'), 0, 0)))

    def test_head_uses_last_section_not_hardcoded_index(self):
        chain = self.create(((0, 0, 0), (1, 0, 0), (1, 2, 0), (1, 2, 0)))
        self.assertEqual(len(chain.frames), 3)
        self.assertEqual(chain.layout.chain_length_cm, 3)
        self.assertEqual(chain.head_position, (1, 2, 0))
        self.assertIs(chain.head_mount_frame, chain.frames[-1])
        self.assertNotEqual(chain.head_mount_frame, chain.frames[1])


if __name__ == '__main__':
    unittest.main()

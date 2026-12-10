"""Prepared proposed-transition position tests; no Unreal or file writes."""

import math
import unittest

from lapa5_closure_transition import transition_section


def sample(d, phi=0.0, s=0.5, center=(0, 0, 0), n=(0, 0, 1), u=(1, 0, 0)):
    return transition_section(center, n, u, d, phi, s)


class ClosureTransitionTests(unittest.TestCase):
    def test_regular_wall_is_in_contact_plane(self):
        for d in (0, 10, 25.9):
            for phi in (0, 0.7, 3):
                read = sample(d, phi)
                self.assertEqual(read.mode, "planar")
                for p in (read.inner, read.outer, read.wall):
                    self.assertAlmostEqual(p[2], d, delta=1e-12)
                self.assertAlmostEqual(math.hypot(*read.inner), 26, delta=1e-12)
                self.assertAlmostEqual(math.hypot(*read.outer), 27, delta=1e-12)

    def test_tapered_wall_connects_inner_pole_to_outer_circle(self):
        for phi in (0, 0.7, 3):
            read = sample(26.5, phi)
            self.assertEqual(read.mode, "tapered")
            self.assertEqual(read.inner, (0, 0, 26))
            self.assertAlmostEqual(read.outer[2], 26.5, delta=1e-12)
            self.assertAlmostEqual(math.hypot(*read.outer), 27, delta=1e-12)
            self.assertEqual(sample(26.5, phi, 0).wall, read.inner)
            self.assertEqual(sample(26.5, phi, 1).wall, read.outer)

    def test_positions_approach_same_inner_tangent_section(self):
        at = sample(26, 0.8)
        for epsilon, bound in ((1e-6, 0.01), (1e-10, 0.0001)):
            for d in (26-epsilon, 26+epsilon):
                read = sample(d, 0.8)
                for p, q in ((read.inner, at.inner), (read.outer, at.outer), (read.wall, at.wall)):
                    self.assertLess(math.dist(p, q), bound)
        # Sampled positional continuity only, not a derivative/speed proof.

    def test_endpoint_collapses_wall_without_plane_from_points(self):
        for phi in (0, 1, math.tau):
            read = sample(27, phi)
            self.assertEqual(read.mode, "closed_endpoint")
            self.assertEqual(read.inner, (0, 0, 26))
            self.assertEqual(read.outer, (0, 0, 27))
            self.assertEqual(read.wall, (0, 0, 26.5))
        near = sample(27-1e-10)
        self.assertLess(math.dist(near.outer, (0, 0, 27)), 0.0001)

    def test_translated_tilted_frame_retains_sphere_and_outer_plane(self):
        center = (10, -20, 30)
        n, u = (0.6, 0, 0.8), (0.8, 0, -0.6)
        for d in (20, 26.5, 27):
            read = sample(d, 1.2, center=center, n=n, u=u)
            self.assertAlmostEqual(math.dist(center, read.outer), 27, delta=1e-12)
            self.assertAlmostEqual(math.dist(center, read.inner), 26, delta=1e-12)
            self.assertAlmostEqual(sum((p-c)*a for p, c, a in zip(read.outer, center, n)), d, delta=1e-12)

    def test_invalid_or_unadmitted_inputs_refuse(self):
        for d in (-1, 27.1, math.nan, math.inf, True):
            with self.subTest(d=d), self.assertRaises(ValueError):
                sample(d)
        for n, u in (((0, 0, 0), (1, 0, 0)), ((0, 0, 2), (1, 0, 0)),
                     ((0, 0, 1), (0, 0, 1))):
            with self.subTest(n=n, u=u), self.assertRaises(ValueError):
                sample(26, n=n, u=u)
        for s in (-0.1, 1.1):
            with self.subTest(s=s), self.assertRaises(ValueError):
                sample(26, s=s)
        with self.assertRaises(ValueError):
            transition_section((0, 0, 0), (0, 0, 1), (1, 0, 0), 20, 0, 0.5, 27, 26)


if __name__ == "__main__":
    unittest.main()

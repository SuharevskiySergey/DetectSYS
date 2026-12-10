"""Prepared R27 candidate tests; no Unreal or asset operations."""

import math
import unittest

from lapa5_claw_rim_calibration import propose_outer_rim_calibration


def contacts(radius=25.0, center=(0.0, 0.0, 0.0)):
    return tuple(tuple(c + radius * v for c, v in zip(center, direction))
                 for direction in ((0.8, 0.0, 0.6), (-0.48, 0.64, 0.6), (-0.48, -0.64, 0.6)))


class ClawRimCalibrationTests(unittest.TestCase):
    def test_target_radii_and_originals_preserved(self):
        source = contacts()
        read = propose_outer_rim_calibration(source, (0, 0, 0), (0, 0, 1))
        self.assertEqual(read.source_contacts, source)
        self.assertEqual(read.target_radius, 27.0)
        for old, new, delta, old_radius in zip(source, read.target_contacts,
                                               read.rigid_translations, read.source_radii):
            self.assertAlmostEqual(old_radius, 25.0, delta=1e-12)
            self.assertAlmostEqual(math.hypot(*new), 27.0, delta=1e-12)
            for p, q, shift in zip(old, new, delta):
                self.assertAlmostEqual(p + shift, q, delta=1e-12)

    def test_direction_preserved_and_radial_shift_is_two(self):
        read = propose_outer_rim_calibration(contacts(), (0, 0, 0), (0, 0, 1))
        for old, new, delta in zip(read.source_contacts, read.target_contacts, read.rigid_translations):
            for p, q in zip(old, new):
                self.assertAlmostEqual(p / 25, q / 27, delta=1e-12)
            self.assertAlmostEqual(math.hypot(*delta), 2.0, delta=1e-12)

    def test_whole_claw_translation_preserves_distances(self):
        read = propose_outer_rim_calibration(contacts(), (0, 0, 0), (0, 0, 1))
        for contact, target, delta in zip(read.source_contacts, read.target_contacts, read.rigid_translations):
            # Synthetic rigid vertices, NOT acceptance of actual tetrahedron seam.
            vertices = (contact, tuple(p + v for p, v in zip(contact, (3, -5, 7))),
                        tuple(p + v for p, v in zip(contact, (-4, 8, 2))))
            shifted = tuple(tuple(p + d for p, d in zip(vertex, delta)) for vertex in vertices)
            self.assertEqual(shifted[0], target)
            for i in range(3):
                for j in range(i + 1, 3):
                    self.assertAlmostEqual(math.dist(vertices[i], vertices[j]),
                                           math.dist(shifted[i], shifted[j]), delta=1e-12)

    def test_target_points_define_expected_plane_circle(self):
        read = propose_outer_rim_calibration(contacts(), (0, 0, 0), (0, 0, 1))
        for actual, expected in zip(read.circle.center, (0, 0, 16.2)):
            self.assertAlmostEqual(actual, expected, delta=1e-12)
        self.assertAlmostEqual(read.circle.radius, 21.6, delta=1e-12)
        for point in read.target_contacts:
            distance = sum(n * p for n, p in zip(read.circle.normal, point))
            self.assertAlmostEqual(distance, read.circle.signed_plane_distance, delta=1e-12)
            self.assertAlmostEqual(math.dist(point, read.circle.center), read.circle.radius, delta=1e-12)

    def test_common_frame_translation_and_already_calibrated(self):
        center = (10, -20, 30)
        read = propose_outer_rim_calibration(contacts(27, center), center, (0, 0, 1))
        for delta in read.rigid_translations:
            self.assertAlmostEqual(math.hypot(*delta), 0.0, delta=1e-12)
        for a, b in zip(read.circle.center, (10, -20, 46.2)):
            self.assertAlmostEqual(a, b, delta=1e-12)

    def test_invalid_and_collapsed_proposals_refuse(self):
        valid = contacts()
        for points in (None, valid[:2], ((0, 0, 0), *valid[1:]), ((0, 0, 25),) * 3,
                       ((math.nan, 0, 25), *valid[1:])):
            with self.subTest(points=points), self.assertRaises(ValueError):
                propose_outer_rim_calibration(points, (0, 0, 0), (0, 0, 1))
        for radius in (0, -27, True, math.nan, math.inf, "27"):
            with self.subTest(radius=radius), self.assertRaises(ValueError):
                propose_outer_rim_calibration(valid, (0, 0, 0), (0, 0, 1), radius)
        for side in ((0, 0, 0), (1, 0, 0), (0, 0, math.inf)):
            with self.subTest(side=side), self.assertRaises(ValueError):
                propose_outer_rim_calibration(valid, (0, 0, 0), side)


if __name__ == "__main__":
    unittest.main()

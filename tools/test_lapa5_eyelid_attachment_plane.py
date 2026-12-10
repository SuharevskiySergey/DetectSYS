"""Prepared standalone plane-circle cases; no Unreal or asset operations."""

import itertools
import math
import unittest

from lapa5_eyelid_attachment_plane import circle_from_attachments


def symmetric_points(angle, radius=27.0, origin=(0.0, 0.0, 0.0)):
    return tuple((origin[0] + radius * math.sin(angle) * math.cos(phi),
                  origin[1] + radius * math.sin(angle) * math.sin(phi),
                  origin[2] + radius * math.cos(angle))
                 for phi in (0.0, math.tau / 3.0, 2.0 * math.tau / 3.0))


class AttachmentPlaneTests(unittest.TestCase):
    def assertVectorClose(self, actual, expected, tolerance=1e-10):
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b, delta=tolerance)

    def test_symmetric_circle_has_analytic_center_and_radius(self):
        for angle in (0.2, 0.5, 1.0):
            result = circle_from_attachments(symmetric_points(angle), (0, 0, 0), 27, (0, 0, 1))
            self.assertVectorClose(result.normal, (0, 0, 1))
            self.assertVectorClose(result.center, (0, 0, 27 * math.cos(angle)))
            self.assertAlmostEqual(result.radius, 27 * math.sin(angle), delta=1e-10)
            self.assertAlmostEqual(result.aperture_radians, angle, delta=1e-12)

    def test_tilted_circle_lies_in_plane_and_on_sphere(self):
        # Rotate about Y: z-axis becomes (sin(tilt),0,cos(tilt)).
        tilt, angle = 0.6, 0.7
        ct, st = math.cos(tilt), math.sin(tilt)
        points = tuple((ct*x + st*z, y, -st*x + ct*z)
                       for x, y, z in symmetric_points(angle))
        normal = (st, 0, ct)
        result = circle_from_attachments(points, (0, 0, 0), 27, normal)
        self.assertVectorClose(result.normal, normal)
        self.assertVectorClose(result.center, tuple(27 * math.cos(angle) * v for v in normal))
        for point in points:
            self.assertAlmostEqual(math.hypot(*point), 27, delta=1e-10)
            self.assertAlmostEqual(sum(n*p for n, p in zip(normal, point)),
                                   result.signed_plane_distance, delta=1e-10)
            self.assertAlmostEqual(math.dist(point, result.center), result.radius, delta=1e-10)

    def test_point_order_does_not_change_oriented_circle(self):
        points = symmetric_points(0.6)
        base = circle_from_attachments(points, (0, 0, 0), 27, (0, 0, 1))
        for order in itertools.permutations(points):
            read = circle_from_attachments(order, (0, 0, 0), 27, (0, 0, 1))
            self.assertVectorClose(read.normal, base.normal)
            self.assertVectorClose(read.center, base.center)
            self.assertAlmostEqual(read.radius, base.radius, delta=1e-10)

    def test_translation_and_uniform_scale(self):
        origin = (10, -20, 40)
        angle, radius = 0.8, 81.0
        result = circle_from_attachments(symmetric_points(angle, radius, origin),
                                         origin, radius, (0, 0, 5))
        self.assertVectorClose(result.center, (10, -20, 40 + radius * math.cos(angle)))
        self.assertAlmostEqual(result.radius, radius * math.sin(angle), delta=1e-10)

    def test_side_reference_changes_cap_not_geometric_circle(self):
        points = symmetric_points(0.6)
        a = circle_from_attachments(points, (0, 0, 0), 27, (0, 0, 1))
        b = circle_from_attachments(points, (0, 0, 0), 27, (0, 0, -1))
        self.assertVectorClose(a.center, b.center)
        self.assertVectorClose(a.normal, tuple(-v for v in b.normal))
        self.assertAlmostEqual(a.radius, b.radius, delta=1e-10)
        self.assertAlmostEqual(a.aperture_radians + b.aperture_radians, math.pi, delta=1e-12)

    def test_degenerate_and_off_sphere_points_refuse_without_repair(self):
        points = symmetric_points(0.6)
        invalid = (((0, 0, 27),) * 3,
                   (points[0], points[0], points[2]),
                   ((27, 0, 0), (27, 1e-5, 0), (27, 2e-5, 0)),
                   ((0, 0, 30), points[1], points[2]))
        for case in invalid:
            with self.subTest(points=case), self.assertRaises(ValueError):
                circle_from_attachments(case, (0, 0, 0), 27, (0, 0, 1))
        with self.assertRaises(ValueError):
            circle_from_attachments(points, (0, 0, 0), 27, (1, 0, 0))

    def test_invalid_numbers_shapes_and_tolerances_refuse(self):
        points = symmetric_points(0.6)
        for radius in (0, -1, True, math.nan, math.inf):
            with self.subTest(radius=radius), self.assertRaises(ValueError):
                circle_from_attachments(points, (0, 0, 0), radius, (0, 0, 1))
        for reference in ((0, 0, 0), (0, 0), (0, True, 1), (math.inf, 0, 1)):
            with self.subTest(reference=reference), self.assertRaises(ValueError):
                circle_from_attachments(points, (0, 0, 0), 27, reference)
        for kwargs in ({"sphere_tolerance": 0}, {"sphere_tolerance": 0.1},
                       {"degeneracy_tolerance": math.nan}, {"degeneracy_tolerance": True}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                circle_from_attachments(points, (0, 0, 0), 27, (0, 0, 1), **kwargs)
        for bad_points in (points[:2], None, ((math.nan, 0, 0), *points[1:])):
            with self.assertRaises(ValueError):
                circle_from_attachments(bad_points, (0, 0, 0), 27, (0, 0, 1))


if __name__ == "__main__":
    unittest.main()

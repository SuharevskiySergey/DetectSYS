"""Prepared CPU endpoint cases; no test execution authorized by preparation.

Uses the source generator in memory only when these tests are explicitly run.
No file writes, Unreal, shader compilation or asset access.
"""

import math
import unittest

from generate_lapa5_lid import build_lid
from lapa5_closed_lid_review import closed_vertex


def point(radius, theta, phi):
    return (radius * math.sin(theta) * math.cos(phi),
            radius * math.sin(theta) * math.sin(phi), radius * math.cos(theta))


def cross_length(a, b, c):
    u = tuple(y - x for x, y in zip(a, b))
    v = tuple(y - x for x, y in zip(a, c))
    return math.hypot(u[1]*v[2] - u[2]*v[1],
                      u[2]*v[0] - u[0]*v[2], u[0]*v[1] - u[1]*v[0])


class ClosedLidReviewTests(unittest.TestCase):
    def test_boundary_longitudes_meet_north_pole(self):
        for radius, surface in ((27, 0), (26, 1)):
            for j in range(65):
                phi = math.tau * j / 64
                read = closed_vertex(point(radius, 0.05, phi), (2*surface + j/64, 1))
                self.assertEqual(read.position[:2], (0.0, 0.0))
                self.assertAlmostEqual(read.position[2], radius, delta=1e-12)

    def test_radius_finite_coordinates_and_normals(self):
        for radius, surface in ((27, 0), (26, 1)):
            for i in range(25):
                theta = 0.05 + i/24 * (math.pi - 0.05)
                read = closed_vertex(point(radius, theta, 0.7), (2*surface + 0.1, 0))
                self.assertTrue(all(math.isfinite(v) for v in (*read.position, *read.normal)))
                self.assertAlmostEqual(math.hypot(*read.position), radius, delta=1e-12)
                self.assertAlmostEqual(math.hypot(*read.normal), 1, delta=1e-12)
                dot = sum(a*b for a, b in zip(read.position, read.normal))
                self.assertAlmostEqual(dot, radius if surface == 0 else -radius, delta=1e-12)

    def test_poles_and_mid_latitude_mapping(self):
        for theta, expected in ((0.05, 0), ((math.pi + 0.05)/2, math.pi/2),
                                (math.pi, math.pi)):
            read = closed_vertex(point(27, theta, 0), (0, 0))
            for actual, target in zip(read.position, point(27, expected, 0)):
                self.assertAlmostEqual(actual, target, delta=1e-12)

    def test_rim_collapses_to_thickness_segment_not_valid_wall(self):
        for radius in (26, 26.5, 27):
            for phi in (0, 1, 2, math.tau):
                read = closed_vertex(point(radius, 0.05, phi), (4, 0))
                self.assertEqual(read.position[:2], (0.0, 0.0))
                self.assertAlmostEqual(read.position[2], radius, delta=1e-12)
                self.assertEqual(read.normal, (0, 0, -1))

    def test_generated_mesh_exposes_degenerate_faces(self):
        vertices, _, uvs, faces = build_lid()
        reads = [closed_vertex(p, uv) for p, uv in zip(vertices, uvs)]
        collapsed_rim = collapsed_shell = valid_shell = 0
        for face in faces:
            a, b, c = (reads[index - 1] for index in face)
            area = cross_length(a.position, b.position, c.position)
            if a.surface == 2:
                self.assertLessEqual(area, 1e-12)
                collapsed_rim += 1
            elif area <= 1e-12:
                collapsed_shell += 1
            else:
                valid_shell += 1
        # Explicitly records the defect: WPO cannot remove zero-area faces.
        self.assertEqual(collapsed_rim, 128)
        self.assertGreater(collapsed_shell, 0)
        self.assertGreater(valid_shell, 0)

    def test_invalid_geometry_refuses_not_implicit_close(self):
        for p, uv in ((None, (0, 0)), ((0, 0, 0), (0, 0)),
                      ((math.nan, 0, 27), (0, 0)), ((0, 0, math.inf), (0, 0)),
                      ((True, 0, 27), (0, 0)), ((0, 0, 27), (6, 0)),
                      ((0, 0, 27), (math.inf, 0)), ((0, 0, 27), (0,))):
            with self.subTest(position=p, uv=uv), self.assertRaises(ValueError):
                closed_vertex(p, uv)


if __name__ == "__main__":
    unittest.main()

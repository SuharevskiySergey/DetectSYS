from fractions import Fraction
from itertools import product
import unittest

from beholder_point_chain_configuration_obstacle import (
    build_box_configuration_planes, verify_box_configuration_planes,
)
from beholder_point_chain_convex_translation import certify_nonincreasing_planar_penetration


class ConfigurationObstacleTests(unittest.TestCase):
    def cube(self):
        return dict(vertices=tuple(product((-1, 1), repeat=3)), box_min=(-1, -1, -1), box_max=(1, 1, 1))

    def test_cube_has_exactly_six_facets_and_feeds_penetration_check(self):
        planes = build_box_configuration_planes(**self.cube())
        expected = {tuple(sign if i == axis else 0 for i in range(3)) + (Fraction(2),)
                    for axis in range(3) for sign in (-1, 1)}
        self.assertEqual(set(planes), expected)
        self.assertEqual(certify_nonincreasing_planar_penetration(planes=planes).initial_min_translation_cm, 2)

    def test_oblique_source_facet_and_edge_edge_facet_survive(self):
        args = dict(vertices=((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)),
                    box_min=(-1, -1, -1), box_max=(1, 1, 1))
        planes = build_box_configuration_planes(**args)
        self.assertIn((-1, -1, -1, Fraction(4)), planes)
        self.assertIn((-1, -1, 0, Fraction(3)), planes)
        verify_box_configuration_planes(**args, planes=planes)

    def test_verifier_refuses_missing_facet_wrong_offset_and_vertex_only_plane(self):
        args = self.cube()
        planes = build_box_configuration_planes(**args)
        cases = ((planes[:-1], 'ridge'),
                 ((planes[0][:3] + (Fraction(3),), *planes[1:]), 'does not support'),
                 (planes + ((1, 1, 1, Fraction(6)),), 'not a facet'))
        for modified, message in cases:
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                verify_box_configuration_planes(**args, planes=modified)

    def test_tiny_rational_displacement_is_preserved(self):
        tiny = Fraction(1, 10**30)
        args = self.cube()
        args['vertices'] = tuple((x, y + tiny, z) for x, y, z in args['vertices'])
        planes = build_box_configuration_planes(**args)
        self.assertIn((0, 1, 0, 2 - tiny), planes)
        self.assertIn((0, -1, 0, 2 + tiny), planes)

    def test_refuses_coplanar_source(self):
        with self.assertRaisesRegex(ValueError, 'full-dimensional'):
            build_box_configuration_planes(vertices=tuple(product((-1, 1), (-1, 1), (0,))),
                                           box_min=(-1, -1, -1), box_max=(1, 1, 1))

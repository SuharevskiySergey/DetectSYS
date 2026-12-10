import math
import unittest

from beholder_point_chain_escape_fixture import (
    DIAMETERS_CM, EYE_RADIUS_CM, PRIMARY, SIBLING, build_escape_fixture, build_escape_fixture_placements,
)


class EscapeFixtureTests(unittest.TestCase):
    def test_samples_preserve_root_and_eye_and_change_axial_length(self):
        a, b, c = build_escape_fixture()
        self.assertEqual([s.fraction for s in (a, b, c)], [0, .5, 1])
        self.assertTrue(all(s.points[0] == a.points[0] and s.points[-1] == a.points[-1] for s in (b, c)))
        self.assertLess(math.dist(*a.points[:2]), math.dist(*b.points[:2]))
        self.assertLess(math.dist(*b.points[:2]), math.dist(*c.points[:2]))

    def test_midpoint_sibling_is_not_an_aabb_only_positive(self):
        a, b, c = build_escape_fixture()
        # Two interior centerline points, one on each section, are inside the box.
        for index, x in enumerate((29.75, 30.25)):
            l, r = b.points[index:index + 2]
            t = (x - l[0]) / (r[0] - l[0])
            p = tuple(u + t * (v - u) for u, v in zip(l, r))
            self.assertTrue(all(lo < v < hi for lo, v, hi in zip(SIBLING.minimum, p, SIBLING.maximum)))
        self.assertLess(a.points[1][1] + max(DIAMETERS_CM) / 2, SIBLING.minimum[1])
        # Near the sibling's X interval the final centerline is far above it,
        # even allowing a full cylinder radius in X and Y.
        min_axis_y = c.points[1][1] - (25 / 30) * (5 + .5)
        self.assertGreater(min_axis_y - 5, SIBLING.maximum[1])

    def test_component_expectations_preserve_primary_and_clear_end(self):
        a, b, c = build_escape_fixture()
        self.assertEqual(a.primary_only, ((PRIMARY.component_id,), (), ()))
        self.assertEqual(a.with_sibling, a.primary_only)
        self.assertEqual(b.with_sibling, ((PRIMARY.component_id, SIBLING.component_id), (SIBLING.component_id,), ()))
        self.assertEqual(c.primary_only, c.with_sibling)
        self.assertEqual(c.with_sibling, ((), (), ()))

    def test_mesh_scales_and_axes_reconstruct_world_endpoints(self):
        for i, placement in enumerate(build_escape_fixture_placements()):
            origin = (8000 + 300 * i, 8000, 8000)
            for k, cylinder in enumerate(placement.sources[:2]):
                self.assertEqual(cylinder.mesh, "Cylinder")
                self.assertEqual(cylinder.scale[:2], (DIAMETERS_CM[k] / 100,) * 2)
                for j, sign in enumerate((-1, 1)):
                    expected = tuple(o + x for o, x in zip(origin, placement.sample.points[k + j]))
                    actual = tuple(c + sign * 50 * cylinder.scale[2] * axis
                                   for c, axis in zip(cylinder.center_cm, cylinder.axial_direction))
                    self.assertLess(math.dist(actual, expected), 1e-9)
            self.assertEqual(placement.sources[2].scale, (EYE_RADIUS_CM / 50,) * 3)

    def test_blocks_are_distinct_and_pose_groups_are_separated(self):
        layouts = build_escape_fixture_placements()
        for layout in layouts:
            self.assertEqual((layout.primary.role, layout.sibling.role), ("primary", "sibling"))
            self.assertEqual(layout.primary.scale, (.5, .2, .2))
            self.assertEqual(layout.sibling.scale, (.01, .01, .01))
        for a, b in zip(layouts, layouts[1:]):
            self.assertEqual(b.primary.center_cm[0] - a.primary.center_cm[0], 300)
            self.assertGreater(b.primary.center_cm[0] - 50 * b.primary.scale[0], a.sources[2].center_cm[0])

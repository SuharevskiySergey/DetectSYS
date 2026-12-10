import itertools
from dataclasses import replace
import math
import unittest

from beholder_point_chain_chaos_face_model import prepare_chaos_face_model, review_fixed_collinear_neighbor_pivot


def sample():
    world = '/Temp/UEDPIE_0_Test.Test'

    def body(path, rotation, center, kind, scale):
        return dict(component_path=f'{world}:PersistentLevel.{path}', has_outer_transform=False,
                    wrapper_kind=kind, wrapper_scale_xyz=scale,
                    body_world=dict(translation_cm=center, rotation_xyzw=rotation, scale_xyz=[1, 1, 1]))

    section = body('Cylinder.Mesh', [0, .70710677, 0, .70710677], [15, 4, 0], 'ScaledConvex', [.1, .1, .3])
    section['inner_convex_vertices_cm'] = list(itertools.product((-30, 50), (-50, 20), (-50, 50)))
    section['component_world'] = {'scale_xyz': [9, 9, 9]}  # Not used on registered geometry.
    block = body('Cube.Mesh', [0, 0, 0, 1], [15, -10, 0], 'None', [1, 1, 1])
    block.update(inner_box_min_cm=[-25, -10, -10], inner_box_max_cm=[25, 10, 10])
    return dict(schema_version=1, world_path=world, atomic_pair_read=False, motion_authorized=False,
                section=section, block=block)


class ChaosFaceModelTests(unittest.TestCase):
    def test_fixed_neighbor_length_and_bend_peak_at_final_angle(self):
        inputs = dict(section_length_cm=30, initial_neighbor_length_cm=20,
                      max_neighbor_length_cm=50, max_joint_bend_deg=120)
        final = review_fixed_collinear_neighbor_pivot(angle_deg=60, **inputs)
        self.assertAlmostEqual(final.peak_neighbor_length_cm, math.sqrt(1900))
        self.assertAlmostEqual(final.peak_joint_bend_deg, 60 + math.degrees(math.atan2(15 * math.sqrt(3), 35)))
        earlier = review_fixed_collinear_neighbor_pivot(angle_deg=30, **inputs)
        self.assertLess(earlier.peak_neighbor_length_cm, final.peak_neighbor_length_cm)
        self.assertLess(earlier.peak_joint_bend_deg, final.peak_joint_bend_deg)

    def test_fixed_neighbor_refuses_each_cap_independently(self):
        inputs = dict(section_length_cm=30, initial_neighbor_length_cm=20, angle_deg=40)
        with self.assertRaisesRegex(ValueError, "Neighbor length cap"):
            review_fixed_collinear_neighbor_pivot(**inputs, max_neighbor_length_cm=20, max_joint_bend_deg=180)
        with self.assertRaisesRegex(ValueError, "Joint bend cap"):
            review_fixed_collinear_neighbor_pivot(**inputs, max_neighbor_length_cm=100, max_joint_bend_deg=40)

    def test_maps_registered_scale_once_and_preserves_radial_phase(self):
        model = prepare_chaos_face_model(sample())
        self.assertEqual(model.fixed_end, (0, 4, 0))
        self.assertEqual(model.initial_length_cm, 30)
        self.assertEqual(model.vertices[0], (0, -5, 3))
        self.assertEqual(model.vertices[-1], (1, 2, -5))
        self.assertEqual(model.box_min, (-10, -20, -10))
        self.assertEqual(model.box_max, (40, 0, 10))

    def test_review_is_conditional_on_explicit_lift_and_guard(self):
        model = prepare_chaos_face_model(sample())
        review = model.review(lift_cm=30, model_guard_cm=.1)
        self.assertAlmostEqual(review.initial_depth_cm, 1)
        self.assertAlmostEqual(review.final_gap_cm, 4 - 5 / 2**.5)
        with self.assertRaises(ValueError):
            model.review(lift_cm=1, model_guard_cm=.1)

    def test_root_controlled_lift_boundary_brackets_the_face_review(self):
        model = prepare_chaos_face_model(sample())
        boundary = model.root_controlled_lift_boundary(model_guard_cm=.1)
        self.assertAlmostEqual(boundary.section_length_cm, 150 / 3.9)
        with self.assertRaises(ValueError):
            model.review(lift_cm=boundary.lift_cm - .001, model_guard_cm=.1)
        self.assertGreater(model.review(lift_cm=boundary.lift_cm + .001, model_guard_cm=.1).final_gap_cm, .1)

    def test_root_boundary_refuses_unsupported_witness_or_guard(self):
        model = prepare_chaos_face_model(sample())
        without_witness = replace(model, vertices=tuple(v for v in model.vertices if not (v[0] == 0 and v[1] == -5)))
        with self.assertRaisesRegex(ValueError, "not on the fixed end"):
            without_witness.root_controlled_lift_boundary(model_guard_cm=.1)
        for guard in (0, 1, 4):
            with self.subTest(guard=guard), self.assertRaises(ValueError):
                model.root_controlled_lift_boundary(model_guard_cm=guard)

    def test_constant_length_pivot_brackets_guard_and_preserves_length(self):
        model = prepare_chaos_face_model(sample())
        pivot = model.root_controlled_pivot_boundary(model_guard_cm=.1)
        self.assertAlmostEqual(math.hypot(30 - pivot.end_setback_cm, pivot.end_rise_cm), 30)
        self.assertAlmostEqual(pivot.end_setback_cm, 6.6)
        for delta, expected_sign in ((-.001, -1), (.001, 1)):
            angle = math.radians(pivot.angle_deg + delta)
            gap = min(4 + u * 30 * math.sin(angle) + y * math.cos(angle) for u, y, _ in model.vertices)
            self.assertGreater(expected_sign * (gap - .1), 0)

    def test_far_end_fixed_collinear_neighbor_must_extend(self):
        model = prepare_chaos_face_model(sample())
        pivot = model.root_controlled_pivot_boundary(model_guard_cm=.1)
        required = pivot.fixed_collinear_neighbor_length_cm(initial_neighbor_length_cm=20)
        self.assertAlmostEqual(required, math.sqrt(20**2 + 2 * 30 * 50 * .22))
        self.assertGreater(required, 20)
        with self.assertRaises(ValueError):
            pivot.fixed_collinear_neighbor_length_cm(initial_neighbor_length_cm=0)

    def test_continuous_pivot_checks_guard_and_other_box_faces(self):
        model = prepare_chaos_face_model(sample())
        result = model.review_constant_length_pivot(angle_deg=40, max_pivot_deg=40, model_guard_cm=.1)
        self.assertAlmostEqual(result.final_gap_cm, 4 - 5 * math.cos(math.radians(40)))
        self.assertAlmostEqual(result.minimum_other_face_slack_cm, 5)

    def test_continuous_pivot_refuses_equality_or_angle_above_cap(self):
        model = prepare_chaos_face_model(sample())
        threshold = model.root_controlled_pivot_boundary(model_guard_cm=.1).angle_deg
        with self.assertRaisesRegex(ValueError, "strictly exceed"):
            model.review_constant_length_pivot(angle_deg=threshold, max_pivot_deg=45, model_guard_cm=.1)
        with self.assertRaisesRegex(ValueError, "explicit cap"):
            model.review_constant_length_pivot(angle_deg=40, max_pivot_deg=39, model_guard_cm=.1)

    def test_continuous_pivot_refuses_missing_edge_or_opposite_face_slack(self):
        model = prepare_chaos_face_model(sample())
        for lo in ((-5.05, -20, -10), (-10, -1.05, -10)):
            with self.subTest(box_min=lo), self.assertRaisesRegex(ValueError, "slack not established"):
                replace(model, box_min=lo).review_constant_length_pivot(
                    angle_deg=40, max_pivot_deg=45, model_guard_cm=.1)

    def test_refuses_unknown_layouts_and_paths(self):
        for mutation in (
            lambda s: s['section']['body_world'].update(rotation_xyzw=[0, .70710677, .0000001, .70710677]),
            lambda s: s['block'].update(has_outer_transform=True),
            lambda s: s['block'].update(component_path=s['section']['component_path']),
            lambda s: s.update(motion_authorized=True),
        ):
            data = sample()
            mutation(data)
            with self.assertRaises(ValueError):
                prepare_chaos_face_model(data)

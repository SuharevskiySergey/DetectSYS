import math
import unittest

from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, SOCKET_ORIGIN
from beholder_point_chain_guide_track import build_guide_track
from beholder_point_chain_head_target import (
    DETOUR_KNOT_FRACTIONS, _section_bounds, _shorten_station_path, _two_knot_offset, head_target_bounds_detours,
    head_target_bounds_profiles, head_target_track_score, project_mesh_bounds_to_leg,
    project_mesh_corners_to_leg, propose_head_target_track,
    _lateral_frame_angles, _station_nodes, _switching_station_paths,
)


class HeadTargetRouteTests(unittest.TestCase):
    def candidate(self, **changes):
        params = dict(point_count=11, max_section_length_cm=100.,
                      target_center_cm=(820., 80., 40.), target_forward=(1., 0., 0.),
                      axial_prefix_cm=100.)
        return propose_head_target_track(**(params | changes))

    def test_early_diagonal_preserves_both_ends_and_goal_axis(self):
        route = self.candidate(lateral_offset_cm=(0., 40., -40.), detour_peak_fraction=.30)
        self.assertIsNotNone(route)
        self.assertEqual(route.points[-11:], (SOCKET_ORIGIN,) * 11)
        self.assertEqual(route.points[10], (820., 80., 40.))
        self.assertEqual(route.points[9][1:], route.points[10][1:])
        self.assertLess(route.points[9][0], route.points[10][0])
        self.assertEqual(route.points[-12][1:], (0., 0.))

    def test_peak_changes_detour_but_not_base_route(self):
        self.assertEqual(self.candidate(), self.candidate(detour_peak_fraction=.30))
        offset = (0., 40., -40.)
        middle = self.candidate(lateral_offset_cm=offset)
        early = self.candidate(lateral_offset_cm=offset, detour_peak_fraction=.30)
        self.assertIsNotNone(middle)
        self.assertIsNotNone(early)
        self.assertNotEqual(early.points, middle.points)

    def test_score_measures_joints_and_axis_changes(self):
        o = SOCKET_ORIGIN
        route = BlueprintRetractionTrack((o, (1., 0., 0.), (1., 1., 0.),
                                         o, (1., 0., 0.), (2., 0., 0.), o, o, o), 3, 3)
        distance, bend, changes, steps = head_target_track_score(route)
        self.assertAlmostEqual(distance, math.sqrt(2.) + 2.)
        self.assertAlmostEqual(bend, math.pi / 2.)
        self.assertAlmostEqual(changes, math.pi / 2.)
        self.assertEqual(steps, 2)

    def test_rejects_peak_outside_supported_interval(self):
        with self.assertRaisesRegex(ValueError, 'Detour peak fraction'):
            self.candidate(detour_peak_fraction=.10)

    def test_two_knots_allow_different_sides_and_keep_seat_and_goal(self):
        early, late = DETOUR_KNOT_FRACTIONS
        first, second = (0., 30., 0.), (0., 0., -30.)
        for t, expected in ((0., SOCKET_ORIGIN), (early, first), (late, second), (1., SOCKET_ORIGIN)):
            with self.subTest(t=t):
                self.assertEqual(_two_knot_offset(t, first, second), expected)
        route = self.candidate(detour_offsets_cm=(first, second))
        self.assertIsNotNone(route)
        self.assertEqual(route.points[-11:], (SOCKET_ORIGIN,) * 11)
        self.assertEqual(route.points[-12][1:], (0., 0.))
        self.assertEqual(route.points[10], (820., 80., 40.))
        self.assertEqual(route.points[9][1:], route.points[10][1:])
        self.assertLess(route.points[9][0], route.points[10][0])

    def test_two_knots_refuse_axial_offsets_and_single_peak_mix(self):
        with self.assertRaisesRegex(ValueError, 'must be lateral'):
            self.candidate(detour_offsets_cm=((1., 30., 0.), (0., 0., -30.)))
        with self.assertRaisesRegex(ValueError, 'no single-peak settings'):
            self.candidate(detour_offsets_cm=((0., 30., 0.), (0., 0., -30.)), detour_peak_fraction=.3)

    def bounds_profiles(self, *boxes):
        return head_target_bounds_profiles(
            target_center_cm=(820., 80., 40.), target_forward=(1., 0., 0.),
            axial_prefix_cm=100., max_section_length_cm=100., obstacle_bounds_cm=boxes,
            padding_cm=10.,
        )

    def test_bounds_candidates_preserve_goal_and_outward_start(self):
        profiles = self.bounds_profiles(((250., -10., -10.), (320., 20., 20.)))
        self.assertEqual(len(profiles), 4)
        self.assertTrue(all(len(p) == 2 for p in profiles))
        route = self.candidate(detour_profile=profiles[0])
        self.assertIsNotNone(route)
        self.assertEqual(route.points[-11:], (SOCKET_ORIGIN,) * 11)
        self.assertEqual(route.points[-12][1:], (0., 0.))
        self.assertEqual(route.points[10], (820., 80., 40.))
        self.assertEqual(route.points[9][1:], route.points[10][1:])

    def test_bounds_merge_overlapping_intervals_but_keep_disjoint_ones(self):
        first = ((250., -10., -10.), (320., 20., 20.))
        overlapping = ((330., -20., -20.), (370., 10., 10.))
        disjoint = ((460., -20., -20.), (510., 10., 10.))
        merged = self.bounds_profiles(first, overlapping)
        separate = self.bounds_profiles(first, disjoint)
        self.assertEqual((len(merged), len(separate)), (4, 16))
        self.assertTrue(all(len(p) == 2 for p in merged))
        self.assertTrue(all(len(p) == 4 for p in separate))

    def bounds_detours(self, *boxes, report=None):
        return head_target_bounds_detours(
            target_center_cm=(820., 80., 40.), target_forward=(1., 0., 0.),
            axial_prefix_cm=100., max_section_length_cm=100., obstacle_bounds_cm=boxes,
            padding_cm=10., report=report,
        )

    def test_bounds_short_approach_pins_the_final_axis_without_clipping_the_box(self):
        diagnostics = []
        detours = self.bounds_detours(((710., 70., 30.), (735., 90., 50.)), report=diagnostics.append)
        self.assertEqual([row['reason'] for row in diagnostics],
                         ['intersects_fixed_span_boundary', 'profiles_generated'])
        self.assertEqual(diagnostics[0]['obstacles'][0]['padded_bounds_cm'],
                         diagnostics[1]['obstacles'][0]['padded_bounds_cm'])
        self.assertGreater(diagnostics[1]['window_x_cm'][1], 745.)
        self.assertEqual(len(detours), 4)
        length, profile = detours[0]
        self.assertEqual(length, 50.)
        route = self.candidate(approach_length_cm=length, detour_profile=profile)
        self.assertIsNotNone(route)
        self.assertEqual(route.points[-11:], (SOCKET_ORIGIN,) * 11)
        self.assertEqual(route.points[-12][1:], (0., 0.))
        self.assertEqual(route.points[9:11], ((770., 80., 40.), (820., 80., 40.)))
        for i in range(route.pose_count):
            pose = route.points[i*11:(i+1)*11]
            self.assertEqual(pose[0], SOCKET_ORIGIN)
            self.assertTrue(all(math.dist(a, b) <= 100. for a, b in zip(pose, pose[1:])))
            if i < route.pose_count-1:
                self.assertNotEqual(pose[-2], pose[-1])

    def test_bounds_short_approach_does_not_rescue_departure_or_unfit_tail(self):
        terminal_crossing = ((710., 70., 30.), (735., 90., 50.))
        departure_crossing = ((95., -5., -5.), (130., 5., 5.))
        oversized_tail = ((710., 70., 30.), (797., 90., 50.))
        self.assertEqual(self.bounds_detours(departure_crossing, terminal_crossing), ())
        self.assertEqual(self.bounds_detours(oversized_tail), ())

    def test_bounds_preserve_default_profiles_when_they_fit(self):
        box = ((250., -10., -10.), (320., 20., 20.))
        self.assertEqual(self.bounds_detours(box),
                         tuple((100., p) for p in self.bounds_profiles(box)))

    def test_mesh_corner_projection_avoids_world_box_inflation(self):
        s = math.sqrt(.5)
        lo, hi = (-1., -1., -1.), (1., 1., 1.)

        def world_to_leg(p):
            x, y, z = p[0]-10., p[1]+20., p[2]-30.
            return s*(x+y), s*(y-x), z

        def mesh_to_leg(p):
            x, y, z = p
            return world_to_leg((10.+s*(2.*x-20.*y), -20.+s*(2.*x+20.*y), 30.+3.*z))

        tight = project_mesh_bounds_to_leg(lo, hi, mesh_to_leg=mesh_to_leg)
        extent = 22.*s
        loose = project_mesh_bounds_to_leg((10.-extent, -20.-extent, 27.),
                                          (10.+extent, -20.+extent, 33.), mesh_to_leg=world_to_leg)
        for bounds, expected in ((tight, ((-2., -20., -3.), (2., 20., 3.))),
                                 (loose, ((-22., -22., -3.), (22., 22., 3.)))):
            for face, expected_face in zip(bounds, expected):
                for value, expected_value in zip(face, expected_face):
                    self.assertAlmostEqual(value, expected_value)

    def test_mesh_corner_projection_with_axis_swap_and_signed_scale(self):
        seen = set()

        def mesh_to_leg(p):
            seen.add(p)
            x, y, z = p
            return 10.-3.*y, 2.*x-4., 6.-.5*z

        bounds = project_mesh_bounds_to_leg((-1., 2., -4.), (3., 6., 8.), mesh_to_leg=mesh_to_leg)
        self.assertEqual(len(seen), 8)
        self.assertEqual(bounds, ((-8., -6., 2.), (4., 2., 8.)))

    @staticmethod
    def tilted_box(y_center):
        s = math.sqrt(.5)
        return project_mesh_corners_to_leg((-50., -2., -3.), (50., 2., 3.),
                                          mesh_to_leg=lambda p: (400.+s*(p[0]-p[1]),
                                                                  y_center+s*(p[0]+p[1]), p[2]))

    def test_oriented_slice_clips_edges_before_lateral_padding(self):
        corners = self.tilted_box(0.)
        lo, hi = _section_bounds(corners, 400., 5., min(p[0] for p in corners), max(p[0] for p in corners))
        y = 10.+2.*math.sqrt(2.)
        self.assertAlmostEqual(lo[0], -y)
        self.assertAlmostEqual(hi[0], y)
        self.assertEqual((lo[1], hi[1]), (-8., 8.))

    def test_oriented_profiles_offer_gap_inside_overlapping_aabbs(self):
        boxes = self.tilted_box(-20.), self.tilted_box(20.)
        full_bounds = tuple((tuple(map(min, zip(*b))), tuple(map(max, zip(*b)))) for b in boxes)
        params = dict(target_center_cm=(820., 0., 0.), target_forward=(1., 0., 0.),
                      axial_prefix_cm=100., max_section_length_cm=100., padding_cm=5.)
        merged = head_target_bounds_profiles(**params, obstacle_bounds_cm=full_bounds)
        separate = head_target_bounds_detours(**params, obstacle_corners_cm=boxes)
        t_mid = (400.-100.)/(720.-100.)
        self.assertEqual(len(merged), 4)
        self.assertTrue(all(any(dy or dz for _, (_, dy, dz) in profile) for profile in merged))
        self.assertTrue(1 <= len(separate) <= 16)
        gap = [profile for length, profile in separate if length == 100.
               and any(abs(t-t_mid) < 1e-10 and abs(offset[1]) <= 20.-10.-2.*math.sqrt(2.)+1e-8
                       for t, offset in profile)
               and any(offset[1] != 0. for _, offset in profile)
               and all(offset[2] == 0. for _, offset in profile)]
        self.assertTrue(gap)
        route = self.candidate(target_center_cm=params['target_center_cm'], detour_profile=gap[0],
                               linear_detour_profile=True)
        self.assertIsNotNone(route)
        self.assertEqual(route.points[-11:], (SOCKET_ORIGIN,)*11)
        self.assertEqual(route.points[10], params['target_center_cm'])
        self.assertEqual(route.points[9][1:], route.points[10][1:])

    def test_oriented_boxes_reuse_short_approach_when_crossing_its_boundary(self):
        box = project_mesh_corners_to_leg((710., 70., 30.), (735., 90., 50.), mesh_to_leg=lambda p: p)
        logs = []
        detours = head_target_bounds_detours(
            target_center_cm=(820., 80., 40.), target_forward=(1., 0., 0.), axial_prefix_cm=100.,
            max_section_length_cm=100., padding_cm=10., obstacle_corners_cm=(box,), report=logs.append,
        )
        self.assertEqual([row['reason'] for row in logs], ['intersects_fixed_span_boundary', 'profiles_generated'])
        self.assertTrue(4 <= len(detours) <= 7)
        self.assertTrue(all(approach == 50. for approach, _ in detours))

    def test_geometry_report_distinguishes_guide_length_from_target_window(self):
        rows = []
        report = lambda reason, details: rows.append((reason, details))
        self.assertIsNone(self.candidate(lateral_offset_cm=(0., 800., 0.), report_rejection=report))
        self.assertIsNone(self.candidate(target_center_cm=(180., 0., 0.), report_rejection=report))
        self.assertEqual(self.candidate(report_rejection=report), self.candidate())
        self.assertEqual([reason for reason, _ in rows], ['guide_length', 'no_curve_window'])
        self.assertEqual(rows[0][1]['reach_cm'], 1000.)
        self.assertGreater(rows[0][1]['guide_cm'], 1000.)
        self.assertEqual(rows[1][1]['end_x_cm'], 80.)

    def test_geometry_report_identifies_overlong_section_in_pinned_track(self):
        rows = []
        guide = (SOCKET_ORIGIN, (160., 0., 0.), (185., 0., 0.))
        track = build_guide_track(guide, 3, 100., 178., pin_final_span=True,
                                  report_rejection=lambda reason, details: rows.append((reason, details)))
        self.assertIsNone(track)
        self.assertEqual(rows, [('section_length', dict(pose_index=0, section_index=0,
                                                       length_cm=160., cap_cm=100.))])

    def test_geometry_report_preserves_bend_guard_detail(self):
        rows = []
        guide = (SOCKET_ORIGIN, (40., 0., 0.), (80., 30., 0.), (120., 30., 0.))
        self.assertIsNotNone(build_guide_track(guide, 4, 100., 178.))
        self.assertIsNone(build_guide_track(guide, 4, 100., 0.,
                          report_rejection=lambda reason, details: rows.append((reason, details))))
        reason, details = rows[0]
        self.assertEqual(len(rows), 1)
        self.assertEqual(reason, 'bend_guard')
        self.assertEqual(details['limit_degrees'], 0.)
        self.assertTrue(details['detail'])

    def test_station_shortening_respects_limits_and_fixed_endpoints(self):
        greedy = ((0., 0., 0.), (10., 0., 0.), (11., 10., 0.), (20., 0., 0.))
        limits = (None, ((0., -1.), (20., 1.)), ((10., -1.), (20., 1.)), None)
        path = _shorten_station_path(greedy, limits)
        self.assertEqual((path[0], path[-1]), (greedy[0], greedy[-1]))
        self.assertEqual(tuple(p[0] for p in path), (0., 10., 11., 20.))
        for (_, y, z), ((y_lo, z_lo), (y_hi, z_hi)) in zip(path[1:-1], limits[1:-1]):
            self.assertTrue(y_lo <= y <= y_hi and z_lo <= z <= z_hi)
        self.assertAlmostEqual(path[1][1], 100./11.)
        self.assertLess(sum(math.dist(a, b) for a, b in zip(path, path[1:])),
                        sum(math.dist(a, b) for a, b in zip(greedy, greedy[1:])))

    def test_linear_profile_length_matches_chords_without_curve_oversampling(self):
        profile = ((.25, (0., 800., 0.)), (.75, (0., 800., 0.)))
        rows = []
        route = self.candidate(target_center_cm=(820., 0., 0.), detour_profile=profile,
                               linear_detour_profile=True,
                               report_rejection=lambda reason, details: rows.append((reason, details)))
        self.assertIsNone(route)
        reason, details = rows[0]
        self.assertEqual(reason, 'guide_length')
        self.assertAlmostEqual(details['guide_cm'], 510.+2.*math.hypot(155., 800.))

    def test_station_graph_samples_joint_side_nodes(self):
        nodes = dict(_station_nodes((10., 0., 0.), (((-2., -3.), (2., 3.)), None)))
        self.assertEqual(len(nodes), 8)
        self.assertNotIn((10., 0., 0.), nodes)
        self.assertEqual(nodes[(10., -2., 0.)], (1, 0))
        self.assertEqual(nodes[(10., -2., -3.)], (1 | 4, 0))

    def test_station_graph_selects_shorter_path_via_shared_corner(self):
        start, finish = SOCKET_ORIGIN, (40., 0., 0.)
        a, corner, b = (10., -2., 0.), (20., -2., -3.), (30., 0., -3.)
        static = tuple((x, -20., 0.) for x in (10., 20., 30.))
        layers = (((a, (1,)), (static[0], (1,))),
                  ((corner, (1 | 4,)), (static[1], (1,))),
                  ((b, (4,)), (static[2], (1,))))
        (length, path), = _switching_station_paths(start, finish, layers)
        self.assertEqual(path, (start, a, corner, b, finish))
        fixed = (start, *static, finish)
        self.assertLess(length, sum(math.dist(u, v) for u, v in zip(fixed, fixed[1:])))

    def test_station_graph_refuses_switch_without_shared_side(self):
        start, finish = SOCKET_ORIGIN, (30., 0., 0.)
        a, b = (10., -2., 0.), (20., 0., -3.)
        self.assertEqual(_switching_station_paths(start, finish, (((a, (1,)),), ((b, (4,)),))), ())

    def test_lateral_frames_include_distinct_projected_mesh_direction(self):
        angle = math.pi/6.
        c, s = math.cos(angle), math.sin(angle)
        box = project_mesh_corners_to_leg((300., -180., -3.), (500., 180., 3.),
                                          mesh_to_leg=lambda p: (p[0], c*p[1]-s*p[2], s*p[1]+c*p[2]))
        frames = _lateral_frame_angles((box, box))
        self.assertEqual(len(frames), 3)
        self.assertEqual(frames[:2], (0., math.pi/4.))
        self.assertAlmostEqual(frames[2], angle)

    def test_rotated_lateral_frame_offers_short_diagonal_detour(self):
        s = math.sqrt(.5)
        box = project_mesh_corners_to_leg((300., -180., -3.), (500., 180., 3.),
                                          mesh_to_leg=lambda p: (p[0], s*(p[1]-p[2]), s*(p[1]+p[2])))
        target = (820., 0., 0.)
        logs = []
        profiles = head_target_bounds_profiles(
            target_center_cm=target, target_forward=(1., 0., 0.), axial_prefix_cm=100.,
            max_section_length_cm=100., padding_cm=5., obstacle_corners_cm=(box,), report=logs.append,
        )
        self.assertTrue(1 <= logs[0]['rotated_frame_profile_count'] <= 3)
        self.assertEqual(logs[0]['rotated_frame_angles_degrees'], (45.,))
        self.assertLessEqual(len(profiles), 16)
        self.assertTrue(all(math.hypot(y, z) < 12. for _, (_, y, z) in profiles[0]))
        self.assertTrue(any(y and z for _, (_, y, z) in profiles[0]))
        route = self.candidate(target_center_cm=target, detour_profile=profiles[0], linear_detour_profile=True)
        self.assertIsNotNone(route)
        self.assertEqual(route.points[10], target)
        self.assertEqual(route.points[9][1:], target[1:])

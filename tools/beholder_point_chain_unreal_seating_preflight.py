"""Seating and separately opted-in extension checks for the straight clear fixture."""

from dataclasses import asdict
import math

from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz
from beholder_point_chain_unreal_track import (
    _owned_sections, _read_points, preflight_unreal_blueprint_retraction_track,
    prepare_unreal_retraction_track, prototype_obstacle_object_types, step_unreal_blueprint_retraction_track,
)


def _same_rotation(a, b):
    return min(math.dist(a, b), math.dist(a, tuple(-x for x in b))) <= 1e-7


def check_clear_fixture_seating(leg, world, rim, *, origin, eye_radius, guard, execute_seating=False,
                                execute_extension=False, obstacle_stamp=None):
    """Check the bore at seat and a lateral positive control, then the actual track."""
    import unreal

    result = {'status': 'stopped', 'controls': [], 'motion_authorized': False}
    types = tuple(prototype_obstacle_object_types())
    try:
        if execute_extension and (not execute_seating or obstacle_stamp is None or not
                unreal.SystemLibrary.parse_param(unreal.SystemLibrary.get_command_line(), 'BeholderClearExtendOnce')):
            raise ValueError('Extension requires a separately opted-in seating fixture')
        baseline = guard()

        def verify():
            if guard() != baseline:
                raise ValueError('The stationary seating fixture changed')

        for label, delta, expected in (
            ('axial_approach', (32, 0, 0), ()),
            ('socket_center', (0, 0, 0), ()),
            ('rim_positive_control', (0, 5, 0), (rim,)),
        ):
            verify()
            center = tuple(x + d for x, d in zip(origin, delta, strict=True))
            raw = unreal.SystemLibrary.sphere_overlap_components(
                leg, unreal.Vector(*center), eye_radius, list(types), None, [])
            if raw is None:
                hits = ()
            elif isinstance(raw, unreal.Array):
                hits = tuple(raw)
            elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
                  and isinstance(raw[1], (unreal.Array, tuple, list)) and raw[0] == bool(len(raw[1]))):
                hits = tuple(raw[1])
            else:
                raise ValueError('Unexpected sphere overlap readback')
            verify()
            result['controls'].append({'case': label, 'center_cm': center,
                                       'hits': tuple(c.get_path_name() for c in hits), 'matched': hits == expected})
            if hits != expected:
                raise ValueError(f'Unexpected hits in {label}')

        start = _read_points(leg)
        verify()
        plan, track = prepare_unreal_retraction_track(
            leg, world, body_center_local_cm=(-100.0, 0.0, 0.0), mode='normal',
            section_order=tuple(range(10)), shortening_steps=4, max_waypoints=41,
            max_joint_bend_degrees=10.0)
        if (track.point_count != 11 or track.pose_count != 41 or start != (True, 11, track.points[:11])
                or track.points[-11:] != ((0.0, 0.0, 0.0),) * 11
                or len(plan.steps) != track.pose_count):
            raise ValueError('The candidate is not the expected bounded 40-edge seating route')
        result['track'] = asdict(track)
        verify()
        preflight = preflight_unreal_blueprint_retraction_track(
            leg, world, track, 0, reverse=False, object_types=types, max_joint_bend_degrees=10.0)
        result['blueprint'] = asdict(preflight)
        verify()
        if preflight.status != 'passed':
            raise ValueError('Blueprint did not admit the complete seating route')
        if execute_seating:
            result['execution'] = execution = {'attempted_steps': 0, 'verified_steps': 0}
            sections = _owned_sections(leg, world)
            root, mount, eye = (leg.get_editor_property(k) for k in ('LegRoot', 'HeadMount', 'TrialEyeSphere'))
            cylinders = tuple(s.get_editor_property('Cylinder') for s in sections)
            editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)

            def fixed_stamp():
                if (editor.get_game_world() != world or leg.get_world() != world or _owned_sections(leg, world) != sections
                        or tuple(leg.get_editor_property(k) for k in ('LegRoot', 'HeadMount', 'TrialEyeSphere', 'TrialSocketRim'))
                        != (root, mount, eye, rim) or tuple(s.get_editor_property('Cylinder') for s in sections) != cylinders):
                    raise ValueError('Fixture ownership changed during seating')
                return (_transform_signature(root.get_world_transform()), _transform_signature(rim.get_world_transform()),
                        rim.get_collision_enabled(), rim.get_collision_object_type(), eye.get_unscaled_sphere_radius(),
                        eye.get_collision_enabled())

            fixed = fixed_stamp()
            if execute_extension:
                module = leg.get_editor_property('HeadModule')
                head = module.get_editor_property('child_actor')
                sensors = tuple(s.get_editor_property('ContactCylinder') for s in sections)

                def cycle_fixed_stamp():
                    if (head is None or head.get_world() != world or head.get_attach_parent_actor() != leg
                            or leg.get_editor_property('HeadModule') != module or module.get_attach_parent() != mount
                            or module.get_editor_property('child_actor') != head
                            or tuple(s.get_editor_property('ContactCylinder') for s in sections) != sensors
                            or any(c is None or c.get_owner() != s for s, c in zip(sections, sensors, strict=True))):
                        raise ValueError('Head or sensor ownership changed during cycle')
                    return fixed_stamp(), obstacle_stamp()

                def live_pose():
                    return (_read_points(leg), tuple(s.get_editor_property('CurrentLength') for s in sections),
                            tuple(c.is_visible() for c in cylinders), tuple(c.get_collision_enabled() for c in sensors),
                            tuple(_transform_signature(t)[1] for t in (
                                *(c.get_world_transform() for c in cylinders), mount.get_world_transform(),
                                head.get_actor_transform())))

                cycle_fixed = cycle_fixed_stamp()
                initial = live_pose()
                if (initial[1:3] != ((100,) * 10, (True,) * 10)
                        or initial[3][4] != unreal.CollisionEnabled.QUERY_ONLY
                        or any(mode not in (unreal.CollisionEnabled.QUERY_ONLY, unreal.CollisionEnabled.NO_COLLISION)
                               for mode in initial[3])):
                    raise ValueError('Unexpected fully extended section state before cycle')

            def verify_fixed():
                if fixed_stamp() != fixed or (execute_extension and cycle_fixed_stamp() != cycle_fixed):
                    raise ValueError('Fixed fixture changed during cycle')

            outward = unreal.Vector(0, 0, 1)
            for index in range(40):
                verify_fixed()
                if index == 39:
                    before_seat = mount.get_world_transform()
                    _, last_rotation, _ = _transform_signature(before_seat)
                    direction = tuple(b - a for a, b in zip(_xyz(before_seat.translation),
                                                             _xyz(before_seat.transform_location(outward)), strict=True))
                    if math.dist(direction, (1, 0, 0)) > .001:
                        raise ValueError('Head must already face outward before final collapse')
                execution['attempted_steps'] += 1
                accepted, next_index = step_unreal_blueprint_retraction_track(
                    leg, world, track, index, reverse=False, object_types=types, max_joint_bend_degrees=10.0)
                if not accepted or next_index != index + 1:
                    raise ValueError(f'Seating step {index}->{index + 1} not verified')
                verify_fixed()
                execution['verified_steps'] += 1

            position, rotation, _ = _transform_signature(mount.get_world_transform())
            execution['all_points_at_socket'] = _read_points(leg) == (True, 11, ((0.0, 0.0, 0.0),) * 11)
            execution['zero_length_sections'] = sum(s.get_editor_property('CurrentLength') == 0 for s in sections)
            execution['hidden_sections'] = sum(not c.is_visible() for c in cylinders)
            execution['head_at_socket'] = math.dist(position, origin) <= .001
            execution['head_retains_outward_frame'] = _same_rotation(rotation, last_rotation)
            if (not all(execution[key] for key in ('all_points_at_socket', 'head_at_socket', 'head_retains_outward_frame'))
                    or execution['zero_length_sections'] != 10 or execution['hidden_sections'] != 10):
                raise ValueError('Final seated pose did not match the required readback')
            if execute_extension:
                extension = result['extension'] = {'status': 'stopped', 'attempted_steps': 0, 'verified_steps': 0}
                seated = live_pose()
                extension['seated_start_verified'] = (
                    seated[0] == (True, 11, track.points[-11:]) and seated[1:4] == (
                        (0,) * 10, (False,) * 10, (unreal.CollisionEnabled.NO_COLLISION,) * 10))
                if not extension['seated_start_verified']:
                    raise ValueError('Extension requires the actual fully seated pose and disabled sensors')
                verify_fixed()
                reverse = preflight_unreal_blueprint_retraction_track(
                    leg, world, track, 40, reverse=True, object_types=types, max_joint_bend_degrees=10.0)
                extension['blueprint'] = asdict(reverse)
                verify_fixed()
                if reverse.status != 'passed' or live_pose() != seated:
                    raise ValueError('Blueprint did not admit extension from the unchanged seated pose')
                for index in range(40, 0, -1):
                    verify_fixed()
                    extension['attempted_steps'] += 1
                    accepted, next_index = step_unreal_blueprint_retraction_track(
                        leg, world, track, index, reverse=True, object_types=types, max_joint_bend_degrees=10.0)
                    if not accepted or next_index != index - 1:
                        raise ValueError(f'Extension step {index}->{index - 1} not verified')
                    verify_fixed()
                    extension['verified_steps'] += 1
                final = live_pose()
                extension['restored'] = dict(zip(('points', 'lengths', 'visibility', 'sensor_modes'),
                                                 (a == b for a, b in zip(initial[:4], final[:4], strict=True)), strict=True))
                extension['restored']['full_rotations'] = all(
                    _same_rotation(a, b) for a, b in zip(initial[4], final[4], strict=True))
                if not all(extension['restored'].values()):
                    raise ValueError('Fully extended pose did not match the original readback')
                extension['status'] = 'completed'
        result['status'] = 'passed'
    except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
        result['reason'] = str(error)
    return result

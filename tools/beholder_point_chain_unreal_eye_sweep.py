"""Read-only 44-cell check of the stock suffix-pivot fixture with an eye proxy.

The caller creates and destroys the disposable PIE fixture. The eye uses the
existing NoCollision sphere as query geometry; neither this function nor its
result enables a collider or grants motion. Claw support/hit traces are separate.
"""

import math
from dataclasses import asdict

from beholder_point_chain_clear_fixture_track import prepare_clear_fixture_track
from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz, require_pie_fixture_actor
from beholder_point_chain_suffix_pivot import build_suffix_pivot_sweep_bounds
from beholder_point_chain_suffix_scene_probe import probe_unreal_suffix_sweep
from beholder_point_chain_unreal_section_contacts import confirm_trial_sensor_axial_shape
from beholder_point_chain_unreal_seating_preflight import check_clear_fixture_seating
from beholder_point_chain_unreal_track import (
    _LEG_CLASS, _owned_sections, _read_points, preflight_unreal_blueprint_retraction_track,
    prototype_obstacle_object_types, step_unreal_blueprint_retraction_track,
)


_WORLD = '/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson'
_HEAD = '/Game/BeholderPrototype/BP_Lapa5_Head.BP_Lapa5_Head_C'
_ORIGIN = (8000.0, 8000.0, 8000.0)
_UNIT = (1.0, 1.0, 1.0)
_POINTS = tuple((100.0 * i, 0.0, 0.0) for i in range(11))


def probe_stock_eye_sweep(expected_world, *, leg_path, leg_tag, block_path, block_tag,
                          clear_control=False, preflight_track=False, manual_pass=False, reverse_pass=False,
                          seating_preflight=False, execute_seating=False, execute_extension=False):
    """A bounded diagnostic, stationary unless the copied host opts in to one pass."""
    import unreal

    def require(condition, reason):
        if not condition:
            raise ValueError(reason)

    require(type(clear_control) is bool, 'Expected an explicit fixture mode')
    require(type(preflight_track) is bool and (not preflight_track or clear_control),
            'Track preflight is exclusive to the separate clear fixture')
    require(type(manual_pass) is bool and (not manual_pass or (clear_control and preflight_track
            and unreal.SystemLibrary.parse_param(unreal.SystemLibrary.get_command_line(), 'BeholderClearManualPass'))),
            'Manual pass requires the explicitly opted-in clear fixture and fresh preflight')
    require(type(reverse_pass) is bool and (not reverse_pass or (manual_pass and
            unreal.SystemLibrary.parse_param(unreal.SystemLibrary.get_command_line(), 'BeholderClearReversePass'))),
            'Reverse pass requires separate opt-in')
    require(type(seating_preflight) is bool and (not seating_preflight or (clear_control and not preflight_track
            and unreal.SystemLibrary.parse_param(unreal.SystemLibrary.get_command_line(), 'BeholderClearSeatingPreflight'))),
            'Seating preflight is exclusive to the clear fixture')
    require(type(execute_seating) is bool and (not execute_seating or (seating_preflight and not manual_pass
            and unreal.SystemLibrary.parse_param(unreal.SystemLibrary.get_command_line(), 'BeholderClearSeatOnce'))),
            'Seating movement requires its own opt-in')
    require(type(execute_extension) is bool and (not execute_extension or (execute_seating
            and unreal.SystemLibrary.parse_param(unreal.SystemLibrary.get_command_line(), 'BeholderClearExtendOnce'))),
            'Extension requires its own opt-in after seating')
    block_center = (8450, 8100 if clear_control else 8000, 8000)

    def near_scale(a, b, tol=1e-7):
        return all(abs(x - y) <= tol for x, y in zip(a, b, strict=True))

    def world_point(local):
        return tuple(a + b for a, b in zip(_ORIGIN, local, strict=True))

    def transform(component):
        return _transform_signature(component.get_world_transform())

    def shape_stamp(component):
        return (component.get_path_name(), transform(component), component.get_collision_enabled(),
                component.get_collision_object_type(), component.is_simulating_physics(),
                component.generate_overlap_events)

    require(expected_world is not None and expected_world.get_path_name() == _WORLD, 'Unexpected PIE world')
    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    leg = require_pie_fixture_actor(expected_world, actor_path=leg_path, tag=leg_tag, class_path=_LEG_CLASS)
    cube = require_pie_fixture_actor(expected_world, actor_path=block_path, tag=block_tag,
                                     class_path='/Script/Engine.StaticMeshActor')
    block = cube.get_editor_property('static_mesh_component')
    components = ('LegRoot', 'HeadMount', 'HeadModule', 'TrialEyeSphere', 'TrialSocketRim')
    root, mount, module, eye, rim = tuple(leg.get_editor_property(k) for k in components)
    head = module.get_editor_property('child_actor')
    require(head is not None and head.get_class().get_path_name() == _HEAD, 'Missing exact LAPA5 child')
    require(isinstance(eye, unreal.SphereComponent), 'Expected the separate eye sphere')
    parts = tuple(sorted(head.get_components_by_class(unreal.PrimitiveComponent), key=lambda c: c.get_name()))
    mesh = next((c for c in parts if c.get_name() == 'HeadMesh'), None)
    require(isinstance(mesh, unreal.SkeletalMeshComponent) and mesh.get_bone_index('Sphere') >= 0,
            'Expected the evaluated Sphere bone on HeadMesh')
    sections = _owned_sections(leg, expected_world)
    require(len(sections) == 10, 'Expected ten owned sections')
    cylinders = tuple(s.get_editor_property('Cylinder') for s in sections)
    sensor = sections[4].get_editor_property('ContactCylinder')
    collision = unreal.CollisionEnabled
    channels = unreal.CollisionChannel

    def read_stamp():
        require(editor.get_game_world() == expected_world and leg.get_world() == expected_world
                and head.get_world() == expected_world and head.get_attach_parent_actor() == leg
                and not head.get_attached_actors(), 'World or head ownership changed')
        require(tuple(leg.get_editor_property(k) for k in components) == (root, mount, module, eye, rim)
                and all(c.get_owner() == leg for c in (root, mount, module, eye, rim))
                and head == module.get_editor_property('child_actor') and eye.get_attach_parent() == mount
                and module.get_attach_parent() == mount and mount.get_attach_parent() == root,
                'Eye fixture attachment changed')
        require(transform(root) == (_ORIGIN, (0, 0, 0, 1), _UNIT)
                and _read_points(leg) == (True, 11, _POINTS)
                and _owned_sections(leg, expected_world) == sections, 'Root or straight section inventory changed')
        require(tuple(s.get_editor_property('Cylinder') for s in sections) == cylinders
                and sections[4].get_editor_property('ContactCylinder') == sensor
                and cube.get_editor_property('static_mesh_component') == block
                and block.get_owner() == cube, 'Collision component identity changed')
        require(tuple(sorted(head.get_components_by_class(unreal.PrimitiveComponent), key=lambda c: c.get_name())) == parts
                and all(c.get_owner() == head for c in parts)
                and all(c.get_collision_enabled() == collision.NO_COLLISION and not c.is_simulating_physics()
                        for c in (*parts, eye, *cylinders)), 'Unexpected collision on head, sphere or render cylinders')
        require(near_scale(transform(mesh)[2], (.25, .25, .25)) and near_scale(transform(eye)[2], _UNIT)
                and near_scale(transform(mount)[2], _UNIT) and mesh.get_bone_index('Sphere') >= 0,
                'Eye calibration scale or bone changed')
        bone = _transform_signature(mesh.get_socket_transform('Sphere', unreal.RelativeTransformSpace.RTS_WORLD))
        center = transform(eye)[0]
        radius = eye.get_unscaled_sphere_radius()
        require(math.dist(center, world_point(_POINTS[-1])) <= .001 and math.dist(center, bone[0]) <= .001
                and abs(radius - 25.001) < .0001, 'Eye proxy does not match the mounted eye center or trial radius')
        require(rim.get_collision_enabled() in (collision.QUERY_ONLY, collision.QUERY_AND_PHYSICS)
                and rim.get_collision_object_type() == channels.ECC_WORLD_STATIC,
                'Expected the socket rim to remain in scene queries')
        require(block.get_editor_property('static_mesh').get_path_name() == '/Engine/BasicShapes/Cube.Cube'
                and transform(block)[:2] == (block_center, (0, 0, 0, 1))
                and near_scale(transform(block)[2], (.1, .1, .1))
                and block.get_collision_enabled() == collision.QUERY_AND_PHYSICS,
                'Unexpected stock cube')
        require(sensor.get_owner() == sections[4] and sensor.get_collision_enabled() == collision.QUERY_ONLY
                and sensor.get_collision_object_type() == channels.ECC_BEHOLDER_SECTION_SENSOR
                and not sensor.is_simulating_physics() and not sensor.generate_overlap_events
                and sensor.get_editor_property('static_mesh').get_path_name() == '/Engine/BasicShapes/Cylinder.Cylinder'
                and transform(sensor) == transform(cylinders[4]), 'Unexpected registered source sensor')

        section_stamps = []
        for i, (section, cylinder) in enumerate(zip(sections, cylinders, strict=True)):
            tr = cylinder.get_world_transform()
            dims = tuple(section.get_editor_property(k) for k in ('RuntimeMaxLength', 'RuntimeDiameter', 'CurrentLength'))
            require(cylinder.get_owner() == section and dims == (100, 10, 100)
                    and cylinder.get_editor_property('static_mesh').get_path_name() == '/Engine/BasicShapes/Cylinder.Cylinder'
                    and near_scale(_transform_signature(tr)[2], (.1, .1, 1)), f'Unexpected section {i} geometry')
            for z, index in ((-50, i), (50, i + 1)):
                require(math.dist(_xyz(tr.transform_location(unreal.Vector(0, 0, z))),
                                  world_point(_POINTS[index])) <= .01, f'Unexpected section {i} axis')
            section_stamps.append((shape_stamp(cylinder), dims))
        # Only the evaluated eye geometry is included; claw transforms are not used as eye bounds.
        stamp = (leg_path, head.get_path_name(), transform(root), transform(mount), transform(module),
                 shape_stamp(eye), radius, bone, shape_stamp(rim), shape_stamp(block), shape_stamp(sensor),
                 tuple(section_stamps))
        return repr(stamp), center, radius

    baseline, center, radius = read_stamp()
    require(confirm_trial_sensor_axial_shape(sensor, 100, tolerance_cm=.01) is True,
            'Could not confirm axial geometry of the registered contact source')
    raw = unreal.SystemLibrary.component_overlap_components(
        sensor, sensor.get_world_transform(), list(prototype_obstacle_object_types()), None, [])
    if raw is None:
        hits = ()
    elif isinstance(raw, unreal.Array):
        hits = tuple(raw)
    elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
            and isinstance(raw[1], (unreal.Array, tuple, list)) and raw[0] == bool(len(raw[1]))):
        hits = tuple(raw[1])
    else:
        raise ValueError('No unambiguous exact initial contact result')
    require(hits == (() if clear_control else (block,)) and read_stamp()[0] == baseline,
            'Unexpected initial section-4 overlap or changed fixture')
    offset = tuple(x - t for x, t in zip(center, world_point(_POINTS[-1]), strict=True))
    cells = build_suffix_pivot_sweep_bounds(
        points=_POINTS, pivot_index=3, angle_deg=10, length_limits_cm=(100,) * 10,
        joint_bend_limits_deg=(10, 10), length_roundoff_cm=1e-9, fixture_suffix_free=True,
        section_radii_cm=(5,) * 10, head_min_from_tip=tuple(v - radius for v in offset),
        head_max_from_tip=tuple(v + radius for v in offset), padding_cm=.1, subdivisions=4,
        max_cells=44, include_fixed_prefix=True)

    def guard():
        stamp, _, _ = read_stamp()
        require(stamp == baseline, 'Stationary fixture or eye changed since start control')
        return stamp

    result = probe_unreal_suffix_sweep(
        expected_world, leg, block, cells, read_fixture_stamp=guard, point_count=11, pivot_index=3,
        angle_deg=10, subdivisions=4, max_queries=44, world_origin=_ORIGIN, include_fixed_prefix=True,
        clear_control=clear_control)
    eye_report = {'center_world_cm': center, 'radius_cm': radius, 'eye_query_proxy_only': True}
    if seating_preflight and result.status == 'CLEAR_CONTROL_MATCHED':
        def obstacle_stamp():
            require(cube.get_world() == expected_world and cube.get_editor_property('static_mesh_component') == block
                    and block.get_owner() == cube, 'Clear fixture cube identity changed')
            return tuple((shape_stamp(c), c.get_editor_property('static_mesh')) for c in (block, rim))

        eye_report['seating_preflight'] = check_clear_fixture_seating(
            leg, expected_world, rim, origin=_ORIGIN, eye_radius=radius, guard=guard, execute_seating=execute_seating,
            execute_extension=execute_extension, obstacle_stamp=obstacle_stamp)
    if preflight_track and result.status == 'CLEAR_CONTROL_MATCHED':
        guard()
        candidate = prepare_clear_fixture_track(initial_points=_read_points(leg)[2])
        preflight = preflight_unreal_blueprint_retraction_track(
            leg, expected_world, candidate.track, 0, reverse=False,
            object_types=prototype_obstacle_object_types(), max_joint_bend_degrees=10.0)
        guard()
        eye_report['track_preflight'] = {
            'blueprint': asdict(preflight), 'candidate': asdict(candidate), 'motion_authorized': False,
        }
        if manual_pass and preflight.status == 'passed':
            def static_stamp():
                require(editor.get_game_world() == expected_world and leg.get_world() == expected_world
                        and cube.get_world() == expected_world and block.get_owner() == cube
                        and cube.get_editor_property('static_mesh_component') == block
                        and leg.get_editor_property('LegRoot') == root
                        and leg.get_editor_property('TrialSocketRim') == rim
                        and leg.get_editor_property('TrialEyeSphere') == eye
                        and _owned_sections(leg, expected_world) == sections,
                        'Manual fixture ownership changed')
                return (transform(root), shape_stamp(block), shape_stamp(rim), eye.get_unscaled_sphere_radius())

            fixed = static_stamp()
            track = candidate.track
            def run_steps(reverse, run):
                try:
                    require(track.point_count == 11 and track.pose_count == 5, 'Unexpected manual track budget')
                    for i in (range(4, 0, -1) if reverse else range(4)):
                        require(static_stamp() == fixed, 'Fixed fixture changed before step')
                        run['attempted_steps'] += 1
                        accepted, index = step_unreal_blueprint_retraction_track(
                            leg, expected_world, track, i, reverse=reverse,
                            object_types=prototype_obstacle_object_types(), max_joint_bend_degrees=10.0)
                        require(static_stamp() == fixed, 'Fixed fixture changed during step')
                        run['steps'].append({'from_index': i, 'returned_index': index, 'accepted': accepted})
                        if not accepted:
                            run['reason'] = 'Blueprint refused the step'
                            return
                        run['verified_steps'] += 1
                    run['status'] = 'completed'
                except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
                    run['reason'] = str(error)

            def empty_run():
                return {'status': 'stopped', 'attempted_steps': 0, 'verified_steps': 0, 'steps': []}

            run = eye_report['manual_pass'] = empty_run()
            run_steps(False, run)
            if reverse_pass and run['status'] == 'completed':
                back = eye_report['reverse_pass'] = empty_run()
                try:
                    require(static_stamp() == fixed, 'Fixed fixture changed before reverse preflight')
                    reverse_check = preflight_unreal_blueprint_retraction_track(
                        leg, expected_world, track, 4, reverse=True,
                        object_types=prototype_obstacle_object_types(), max_joint_bend_degrees=10.0)
                    back['blueprint'] = asdict(reverse_check)
                    require(static_stamp() == fixed and reverse_check.status == 'passed',
                            'Reverse preflight did not pass')
                    run_steps(True, back)
                    if back['status'] == 'completed':
                        back['restored_points'] = _read_points(leg) == (True, 11, _POINTS)
                        require(back['restored_points'], 'Return did not restore the exact starting points')
                except (AttributeError, OverflowError, RuntimeError, TypeError, ValueError) as error:
                    back['status'] = 'stopped'
                    back['reason'] = str(error)
    return result, eye_report

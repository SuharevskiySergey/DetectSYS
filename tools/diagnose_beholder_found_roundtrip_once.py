"""One guarded roundtrip on the eye stand; save the selected route and outcome."""
import importlib
import json
import math
from pathlib import Path
import runpy
import sys
import time
import traceback
import uuid

import unreal as u


def run(folder, *, late_block=False, check_late_return=False, execute_late_return=False,
        manual_session=False):
    import beholder_point_chain_extension_search as model
    from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz
    from beholder_point_chain_unreal_track import (
        _directed_preflight_output_values, _owned_sections, _read_points,
        _step_output_values, prototype_obstacle_object_types,
    )

    importlib.reload(model)
    api = runpy.run_path(str(folder / 'beholder_point_chain_body_visual_stand.py'))
    adapter = runpy.run_path(str(folder / 'beholder_point_chain_unreal_extension.py'))
    search = adapter['search_seated_leg7']
    assert not check_late_return or late_block
    assert not execute_late_return or check_late_return
    assert not manual_session or execute_late_return
    limit = 178.
    assert model.MODEL_MAX_JOINT_BEND_DEGREES == limit
    mark = 'BEHOLDER_LEG7_FOUND_LATE_BLOCK_ONCE' if late_block else 'BEHOLDER_LEG7_FOUND_ROUNDTRIP_ONCE'
    if check_late_return:
        mark = 'BEHOLDER_LEG7_LATE_RETURN_PREFLIGHT_ONCE'
    if execute_late_return:
        mark = 'BEHOLDER_LEG7_LATE_RETURN_EXECUTION_ONCE'
    if manual_session:
        mark = 'BEHOLDER_LEG7_MANUAL_SESSION_ONCE'
    base, name = api['BASE'], api['EYE_MAP']
    pie = base + 'UEDPIE_0_' + name + '.' + name
    editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    levels = u.get_editor_subsystem(u.LevelEditorSubsystem)
    assert editor.get_game_world() is None and not levels.is_in_play_in_editor()
    assert editor.get_editor_world().get_path_name() == base + name + '.' + name
    assert not u.EditorLoadingAndSavingUtils.get_dirty_map_packages()
    prefix = 'Leg7FoundLateBlock_' if late_block else 'Leg7FoundRoundtrip_'
    if check_late_return:
        prefix = 'Leg7LateReturnPreflight_'
    if execute_late_return:
        prefix = 'Leg7LateReturnExecution_'
    if manual_session:
        prefix = 'Leg7ManualSession_'
    out = Path(u.Paths.project_saved_dir()).resolve() / (prefix + uuid.uuid4().hex[:12] + '.json')
    expiry = time.monotonic() + 90
    leg = center = None
    owned = False
    phase = 'readiness'
    tag = u.Name('Leg7FoundRoundtripCube')
    late_tag = u.Name('Leg7FoundLateBlockCube')
    finish_late = None
    report = dict(schema=1, map=base+name, bend_limit_deg=limit, goal_local_cm=(950., 0., 0.),
                  coordinate_frame='LegRoot local centimeters', pose_order='extended to seated',
                  seating_steps=0, extension_steps=0, return_steps=0, map_save_requested=False)

    def seat(w):
        nonlocal leg, center, phase
        phase = 'straight seating'
        sys.path.insert(0, str(folder))
        try:
            api['run']('init')
            for k in range(4, 41, 4):
                api['run']('in')
                assert getattr(sys, api['SESSION'])[4] == k
                report['seating_steps'] = k
        finally:
            sys.path.remove(str(folder))
        session = getattr(sys, api['SESSION'])
        assert session[0] == w and session[5][0] == (True, 11, api['POSES'][40])
        leg = session[1]
        center = _xyz(leg.get_editor_property('LegRoot').get_world_transform().transform_location(u.Vector(560, 0, 0)))
        phase = 'awaiting cube'
        u.log(f'{mark}: READY_FOR_CUBE location={center}')

    def roundtrip(w, cube):
        nonlocal phase, finish_late
        phase = 'fixture'
        c = cube.get_editor_property('static_mesh_component')
        assert math.dist(center, _xyz(cube.get_actor_location())) < .001
        assert math.dist((.06,)*3, _xyz(cube.get_actor_transform().scale3d)) < 1e-5
        assert c.get_editor_property('static_mesh').get_path_name() == '/Engine/BasicShapes/Cube.Cube'
        root = leg.get_editor_property('LegRoot')
        shell = leg.get_editor_property('BodyQueryShell')
        eye = leg.get_editor_property('GameplayEyeCollision')
        mount = leg.get_editor_property('HeadMount')
        sections = _owned_sections(leg, w)
        assert len(sections) == 10 and shell and shell.get_world() == w
        cylinders = tuple(s.get_editor_property('Cylinder') for s in sections)
        sensors = tuple(s.get_editor_property('ContactCylinder') for s in sections)
        no = u.CollisionEnabled.NO_COLLISION

        def fixed():
            assert editor.get_game_world() == leg.get_world() == cube.get_world() == w
            assert leg.get_editor_property('BodyQueryShell') == shell and _owned_sections(leg, w) == sections
            assert c.get_collision_enabled() in (u.CollisionEnabled.QUERY_ONLY, u.CollisionEnabled.QUERY_AND_PHYSICS)
            assert c.get_collision_object_type() == u.CollisionChannel.ECC_WORLD_STATIC
            return tuple(_transform_signature(x.get_world_transform()) for x in (root, shell, c))

        before = fixed()
        report['cube_world_cm'] = center
        report['cube_side_cm'] = 6.
        phase = 'search'
        params = dict(goal_x_cm=950., axial_prefix_cm=100., lateral_offsets_cm=(60.,),
                      max_preflights=5, max_joint_bend_degrees=limit)
        session = adapter['Leg7StandRouteSession'](leg, w, **params) if manual_session else None
        result = session.search_result if session else search(leg, w, **params)
        if session:
            assert (session.status, session.last_verified_pose_index) == ('extension_ready', 40)
            report['manual_session'] = True
        report['search_attempts'] = result.attempts
        track = result.track
        assert result.status == 'selected' and track and (track.point_count, track.pose_count, len(track.points)) == (11, 41, 451)
        assert result.attempts == (((0., 0.), (False, 6, 19)), ((60., 0.), (True, 0, -1)))
        poses = [track.points[i:i+11] for i in range(0, len(track.points), 11)]
        assert poses[0][-1] == (950., 0., 0.) and poses[40] == api['POSES'][40]
        report['poses'] = poses
        types = list(prototype_obstacle_object_types())
        vectors = [u.Vector(*p) for p in track.points]

        def check(i):
            assert fixed() == before and _read_points(leg) == (True, 11, poses[i]), i
            assert eye.get_attach_parent() == mount and eye.get_collision_enabled() == u.CollisionEnabled.QUERY_ONLY
            tip = root.get_world_transform().transform_location(u.Vector(*poses[i][-1]))
            assert math.dist(_xyz(tip), _xyz(eye.get_world_location())) < .001, i

        def step(i, reverse):
            check(i)
            j = i + (-1 if reverse else 1)
            raw = leg.call_method('StepBendCheckedSocketRetractionTrack', (vectors, i, reverse, types, limit))
            status = _step_output_values(u, raw, vectors, types)
            assert status == (True, j), (i, j, status)
            check(j)

        def verify_seated():
            nonlocal phase
            phase = 'final seated checks'
            check(40)
            assert all(s.get_editor_property('CurrentLength') == 0 for s in sections)
            assert all(not x.is_visible() and x.get_collision_enabled() == no for x in cylinders)
            assert all(x.get_collision_enabled() == no for x in sensors)
            radial = u.MathLibrary.quat_rotate_vector(root.get_world_transform().rotation, u.Vector(1, 0, 0))
            facing = u.MathLibrary.quat_rotate_vector(mount.get_world_transform().rotation, u.Vector(0, 0, 1))
            assert math.dist(_xyz(radial), _xyz(facing)) < 1e-6
            report['final_seated'] = dict(points=11, sections_hidden=10, sensors_disabled=10, head_outward=True)

        for i in range(40, 1 if late_block else 0, -1):
            phase = f'extension {i}->{i-1}'
            if session:
                check(i)
                assert session.step_extension() == (True, i-1)
                assert (session.status, session.last_verified_pose_index) == ('extension_ready', i-1)
                check(i-1)
            else:
                step(i, True)
            report['extension_steps'] += 1
        if late_block:
            check(1)
            tf = root.get_world_transform()
            a = tf.transform_location(u.Vector(*poses[1][-1]))
            b = tf.transform_location(u.Vector(*poses[0][-1]))
            gap = math.dist(_xyz(a), _xyz(b))
            radius = eye.get_scaled_sphere_radius()
            assert gap + 4. > radius + math.sqrt(3.) and 4. < radius
            late_center = b + (b-a) * (4./gap)
            report['late_cube_world_cm'] = _xyz(late_center)

            def overlaps(at):
                hits = u.SystemLibrary.sphere_overlap_components(leg, at, radius, types, None, [])
                if hits is None:
                    return ()
                if isinstance(hits, u.Array):
                    return tuple(hits)
                assert isinstance(hits, (list, tuple)) and len(hits) == 2 and type(hits[0]) is bool
                assert hits[0] == bool(len(hits[1]))
                return tuple(hits[1])

            def attempt(second):
                nonlocal phase
                phase = 'late cube controls'
                check(1)
                comp = second.get_editor_property('static_mesh_component')
                assert second.get_world() == w and math.dist(_xyz(second.get_actor_location()), _xyz(late_center)) < .001
                assert math.dist((.02,)*3, _xyz(second.get_actor_transform().scale3d)) < 1e-5
                assert comp.get_editor_property('static_mesh').get_path_name() == '/Engine/BasicShapes/Cube.Cube'
                assert comp.get_collision_enabled() in (u.CollisionEnabled.QUERY_ONLY, u.CollisionEnabled.QUERY_AND_PHYSICS)
                assert comp.get_collision_object_type() == u.CollisionChannel.ECC_WORLD_STATIC
                assert comp not in overlaps(a) and comp in overlaps(b)
                phase = 'attempt last step once'
                before_cube = _transform_signature(comp.get_world_transform())
                before_leg = tuple(_transform_signature(x.get_world_transform()) for x in (eye, mount, *cylinders, *sensors))
                if session:
                    status = session.step_extension()
                    assert (session.status, session.last_verified_pose_index) == ('extension_blocked', 1)
                    report['blocked_session_status'] = session.status
                else:
                    raw = leg.call_method('StepBendCheckedSocketRetractionTrack', (vectors, 1, True, types, limit))
                    status = _step_output_values(u, raw, vectors, types)
                report['blocked_step'] = status
                assert status == (False, 1), status
                check(1)
                assert _transform_signature(comp.get_world_transform()) == before_cube
                assert tuple(_transform_signature(x.get_world_transform()) for x in (eye, mount, *cylinders, *sensors)) == before_leg
                report['points_unchanged'] = 11
                if check_late_return:
                    phase = 'return preflight after blocked step'
                    returned = session.request_return() if session else adapter['preflight_leg7_return'](
                        leg, w, track, last_verified_pose_index=1, max_joint_bend_degrees=limit,
                    )
                    if session:
                        assert (session.status, session.last_verified_pose_index) == ('return_ready', 1)
                    report['return_preflight'] = returned.blueprint_result
                    report['return_status'] = returned.status
                    check(1)
                    assert _transform_signature(comp.get_world_transform()) == before_cube
                    assert tuple(_transform_signature(x.get_world_transform()) for x in (eye, mount, *cylinders, *sensors)) == before_leg
                    assert returned.status == 'passed' and returned.blueprint_result == (True, 0, -1), returned
                    assert returned.track and returned.track.pose_count == 40 and returned.track.points == track.points[11:]
                    report['return_candidate_poses'] = returned.track.pose_count
                    u.log(f'{mark}: RETURN_OK transitions=39 cursor=1 return_steps=0')
                    if execute_late_return:
                        return_vectors = [u.Vector(*p) for p in returned.track.points]
                        cube_mode = comp.get_collision_enabled()

                        def check_late_cube():
                            assert second.get_world() == w and second.get_editor_property('static_mesh_component') == comp
                            assert _transform_signature(comp.get_world_transform()) == before_cube
                            assert comp.get_collision_enabled() == cube_mode
                            assert comp.get_collision_object_type() == u.CollisionChannel.ECC_WORLD_STATIC

                        for i in range(returned.track.pose_count - 1):
                            phase = f'late return {i}->{i+1}'
                            check(i+1)  # The candidate excludes original pose 0.
                            check_late_cube()
                            if session:
                                status = session.step_return()
                                expected_status = 'seated' if i == 38 else 'return_ready'
                                assert (session.status, session.last_verified_pose_index) == (expected_status, i+2)
                            else:
                                raw = leg.call_method('StepBendCheckedSocketRetractionTrack', (
                                    return_vectors, i, False, types, limit,
                                ))
                                status = _step_output_values(u, raw, return_vectors, types)
                            assert status == (True, i+1), (i, status)
                            check(i+2)
                            check_late_cube()
                            report['return_steps'] += 1
                        verify_seated()
                        if session:
                            report['final_session_status'] = session.status

            finish_late = attempt
            phase = 'awaiting late cube'
            u.log(f'{mark}: READY_FOR_LATE_CUBE location={_xyz(late_center)}')
            return
        report['extended_eye_world_cm'] = _xyz(eye.get_world_location())
        phase = 'return preflight'
        check(0)
        raw = leg.call_method('PreflightDirectedSocketRetractionTrack', (vectors, 0, False, types, limit))
        check(0)
        status = _directed_preflight_output_values(u, raw, vectors, types)
        report['return_preflight'] = status
        assert status == (True, 0, -1), status
        for i in range(40):
            phase = f'return {i}->{i+1}'
            step(i, False)
            report['return_steps'] += 1
        verify_seated()

    def tick(_dt):
        try:
            if time.monotonic() > expiry:
                raise RuntimeError('Diagnostic deadline')
            w = editor.get_game_world()
            if w is None:
                if leg is not None:
                    raise RuntimeError('Play closed during diagnostic')
                return
            assert w.get_path_name() == pie
            cubes = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor) if a.actor_has_tag(tag)]
            if leg is None:
                gs = u.GameplayStatics.get_game_state(w)
                if not gs or not gs.has_begun_play() or u.GameplayStatics.get_time_seconds(w) < 1.:
                    return
                assert not cubes
                seat(w)
                return
            if not cubes:
                return
            cube, = cubes
            if finish_late is not None:
                late = [a for a in u.GameplayStatics.get_all_actors_of_class(w, u.StaticMeshActor) if a.actor_has_tag(late_tag)]
                if not late:
                    return
                second, = late
                finish_late(second)
            else:
                roundtrip(w, cube)
                if late_block:
                    return
            report['status'] = 'passed'
            u.log(f'{mark}: PASS extension={report["extension_steps"]} return={report["return_steps"]} '
                  f'blocked={report.get("blocked_step")} seated={"final_seated" in report}')
        except Exception:
            report.update(status='stopped', phase=phase, error=traceback.format_exc())
            u.log_error(f'{mark}: STOP {phase} {report["error"]}')
        try:
            with out.open('x', encoding='utf-8') as fp:
                json.dump(report, fp, indent=2, allow_nan=False)
                fp.write('\n')
            u.log(f'{mark}: REPORT {out}')
        finally:
            u.unregister_slate_post_tick_callback(handle)
            w = editor.get_game_world()
            if owned and w and w.get_path_name() == pie and levels.is_in_play_in_editor():
                session = getattr(sys, api['SESSION'], None)
                if session and session[0] == w:
                    delattr(sys, api['SESSION'])
                levels.editor_request_end_play()
                u.log(mark + ': END_REQUESTED')

    handle = u.register_slate_post_tick_callback(tick)
    try:
        levels.editor_request_begin_play()
        owned = True
        u.log(f'{mark}: BEGIN_REQUESTED report={out}')
    except Exception:
        u.unregister_slate_post_tick_callback(handle)
        raise


if __name__ == '__main__':
    tools_dir = Path(__file__).resolve().parent
    sys.path.insert(0, str(tools_dir))
    try:
        run(tools_dir, late_block=sys.argv[1:] == ['late-block'])
    finally:
        sys.path.remove(str(tools_dir))

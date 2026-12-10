"""One explicit S-extension demonstration on the isolated eye stand."""
import inspect
import math
from pathlib import Path
import runpy
import sys
import time
import traceback
import uuid

import unreal as u


def show(*, with_obstacle=False):
    from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz
    from beholder_point_chain_unreal_track import (
        _directed_preflight_output_values, _read_points, _step_output_values,
        prototype_obstacle_object_types,
    )

    mark = 'BEHOLDER_LEG7_S_OBSTACLE_ONCE' if with_obstacle else 'BEHOLDER_LEG7_S_SHOW_ONCE'
    folder = Path(__file__).resolve().parent
    api = runpy.run_path(str(folder / 'beholder_point_chain_body_visual_stand.py'))
    helpers = runpy.run_path(str(folder / 'beholder_point_chain_body_stand.py'))
    assert 'own_eye' in inspect.signature(helpers['check_stationary_body_shell']).parameters
    limit = 10.0  # Demonstration threshold only.
    track = helpers['prepare_leg7_s_candidate'](max_joint_bend_degrees=limit)
    n = track.point_count
    poses = tuple(track.points[k:k+n] for k in range(0, len(track.points), n))
    assert n == 11 and len(poses) == 41 and poses[40] == api['POSES'][40]
    shots = {40: '01_seated.png', 20: '02_halfway.png', 0: '03_s_extended.png'}
    obstacle_tag = u.Name('Leg7SDemoObstacle')
    if with_obstacle:
        shots = {12: '01_before_cube.png', 8: '02_beside_cube.png', 0: '03_past_cube.png'}
    base, name = api['BASE'], api['EYE_MAP']
    editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    levels = u.get_editor_subsystem(u.LevelEditorSubsystem)
    assert editor.get_editor_world().get_path_name() == base + name + '.' + name
    assert editor.get_game_world() is None and not levels.is_in_play_in_editor()
    assert not u.EditorLoadingAndSavingUtils.get_dirty_map_packages()
    pie = base + 'UEDPIE_0_' + name + '.' + name
    prefix = 'Leg7SObstacle_' if with_obstacle else 'Leg7SDemo_'
    out = Path(u.Paths.project_saved_dir()).resolve() / 'Screenshots' / (prefix + uuid.uuid4().hex[:8])
    out.mkdir(parents=True, exist_ok=False)
    expiry = time.monotonic() + 90
    due = 0.0
    index = 40
    leg = controller = pawn = None
    owned = False
    pending = None
    captured = set()
    phase = 'readiness'
    obstacle = None
    obstacle_pose = None
    obstacle_center = None

    def prepare(world):
        nonlocal leg, controller, pawn, phase, due, obstacle_center
        phase = 'straight seating'
        api['run']('init')
        for k in range(4, 41, 4):
            api['run']('in')
            assert getattr(sys, api['SESSION'])[4] == k
        active, leg, shell, _, cursor, snapshot = getattr(sys, api['SESSION'])
        assert active == world and cursor == 40
        assert snapshot[:4] == ((True, n, poses[40]), (0,)*10, (False,)*10,
                                (u.CollisionEnabled.NO_COLLISION,)*10)
        phase = 'preflight before obstacle'
        clean = straight if with_obstacle else vectors
        assert preflight(clean) == (True, 0, -1)
        assert _read_points(leg) == (True, n, poses[40])
        phase = 'camera setup'
        controller = u.GameplayStatics.get_player_controller(world, 0)
        pawn = u.GameplayStatics.get_player_pawn(world, 0)
        assert controller and isinstance(pawn, u.SpectatorPawn) and pawn.get_world() == world
        rt = leg.get_editor_property('LegRoot').get_world_transform()
        at = rt.transform_location(u.Vector(365, 40, 0))
        eye = rt.transform_location(u.Vector(365, -180, 830))
        local_up = u.MathLibrary.quat_rotate_vector(rt.rotation, u.Vector(0, 1, 0))
        rot = u.MathLibrary.make_rot_from_xz(at - eye, local_up)
        pawn.set_actor_location_and_rotation(eye, rot, False, True)
        controller.set_control_rotation(rot)
        assert math.dist(_xyz(pawn.get_actor_location()), _xyz(eye)) < .01
        fixed[:] = [shell, _transform_signature(rt), _transform_signature(shell.get_world_transform())]
        if with_obstacle:
            obstacle_center = rt.transform_location(u.Vector(780, 0, 0))
            u.log(f'{mark}: READY_FOR_CUBE location={_xyz(obstacle_center)}')
        due = time.monotonic() + 0.6

    def preflight(route):
        args = (route, 40, True, types, limit)
        raw = leg.call_method('PreflightDirectedSocketRetractionTrack', args)
        return _directed_preflight_output_values(u, raw, route, types)

    def verify_obstacle(world):
        nonlocal obstacle, obstacle_pose, phase
        phase = 'wait for cube'
        found = [a for a in u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor)
                 if a.actor_has_tag(obstacle_tag)]
        if not found:
            return False
        phase = 'compare routes with cube'
        actor, = found
        component = actor.get_editor_property('static_mesh_component')
        assert actor.get_world() == world and component.is_visible()
        assert math.dist(_xyz(actor.get_actor_location()), _xyz(obstacle_center)) < .01
        assert math.dist(_xyz(actor.get_actor_transform().scale3d), (.10,)*3) < .0001
        assert component.get_editor_property('static_mesh').get_path_name() == '/Engine/BasicShapes/Cube.Cube'
        assert component.get_collision_enabled() in (u.CollisionEnabled.QUERY_ONLY, u.CollisionEnabled.QUERY_AND_PHYSICS)
        assert component.get_collision_object_type() == u.CollisionChannel.ECC_WORLD_STATIC
        result = preflight(straight)
        assert result[0] is False and result[1] == 6 and 0 < result[2] <= 40, result
        curved = preflight(vectors)
        assert curved == (True, 0, -1), curved
        assert _read_points(leg) == (True, n, poses[40])
        obstacle = component
        obstacle_pose = _transform_signature(obstacle.get_world_transform())
        u.log(f'{mark}: ROUTES straight={result} S={curved} blocker={component.get_path_name()}')
        return True

    def advance():
        nonlocal index, due
        shell, root_tf, shell_tf = fixed
        assert leg.get_editor_property('BodyQueryShell') == shell
        assert _transform_signature(leg.get_editor_property('LegRoot').get_world_transform()) == root_tf
        assert _transform_signature(shell.get_world_transform()) == shell_tf
        if with_obstacle:
            assert obstacle.get_owner().get_world() == leg.get_world()
            assert _transform_signature(obstacle.get_world_transform()) == obstacle_pose
            assert obstacle.get_collision_enabled() in (u.CollisionEnabled.QUERY_ONLY, u.CollisionEnabled.QUERY_AND_PHYSICS)
        assert _read_points(leg) == (True, n, poses[index])
        target = index - 1
        raw = leg.call_method('StepBendCheckedSocketRetractionTrack', (vectors, index, True, types, limit))
        result = _step_output_values(u, raw, vectors, types)
        assert result == (True, target), (index, target, result)
        assert _read_points(leg) == (True, n, poses[target]), target
        index = target
        due = time.monotonic() + 0.09

    def tick(_dt):
        nonlocal pending, phase, due
        try:
            now = time.monotonic()
            if now > expiry:
                raise RuntimeError('Demonstration deadline exceeded')
            world = editor.get_game_world()
            if world is None:
                if leg is not None:
                    raise RuntimeError('Play closed before demonstration finished')
                return
            assert world.get_path_name() == pie
            if leg is None:
                gs = u.GameplayStatics.get_game_state(world)
                if not gs or not gs.has_begun_play() or u.GameplayStatics.get_time_seconds(world) < 1.:
                    return
                sys.path.insert(0, str(folder))
                try:
                    prepare(world)
                finally:
                    sys.path.remove(str(folder))
                return
            if now < due:
                return
            if with_obstacle and obstacle is None and not verify_obstacle(world):
                return
            if pending:
                phase = 'capture completion'
                image, deadline = pending
                if not image.is_file() or not image.stat().st_size:
                    if now > deadline:
                        raise RuntimeError('No screenshot written: ' + image.name)
                    return
                captured.add(index)
                pending = None
                u.log(f'{mark}: FRAME extension_step={40-index} {image}')
                due = now + 0.3
                return
            if index in shots and index not in captured:
                phase = 'capture request'
                image = out / shots[index]
                u.AutomationLibrary.take_high_res_screenshot(1280, 720, image.as_posix(), force_game_view=False)
                pending = (image, now + 20)
                return
            if index > 0:
                phase = 'S extension'
                advance()
                return
            assert len(captured) == 3
            u.log(mark + ': PASS straight_seating=40 s_extension=40 frames=3')
        except Exception:
            u.log_error(f'{mark}: STOP phase={phase} verified_extension_steps={40-index} {traceback.format_exc()}')
        u.unregister_slate_post_tick_callback(handle)
        world = editor.get_game_world()
        if owned and world and world.get_path_name() == pie and levels.is_in_play_in_editor():
            session = getattr(sys, api['SESSION'], None)
            if session and session[0] == world:
                delattr(sys, api['SESSION'])
            levels.editor_request_end_play()
            u.log(mark + ': END_REQUESTED')

    vectors = [u.Vector(*p) for p in track.points]
    straight = [u.Vector(*p) for pose in api['POSES'] for p in pose]
    types = list(prototype_obstacle_object_types())
    fixed = []
    handle = u.register_slate_post_tick_callback(tick)
    try:
        levels.editor_request_begin_play()
        owned = True
        u.log(f'{mark}: BEGIN_REQUESTED {out}')
    except Exception:
        u.unregister_slate_post_tick_callback(handle)
        raise


if __name__ == '__main__':
    tools_path = str(Path(__file__).resolve().parent)
    sys.path.insert(0, tools_path)
    try:
        show(with_obstacle=sys.argv[1:] == ['obstacle'])
    finally:
        sys.path.remove(tools_path)

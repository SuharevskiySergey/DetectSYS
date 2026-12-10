"""One explicit head-target stand run; no map saves or fixture edits."""
import math
from pathlib import Path
import runpy
import sys
import time
import traceback


LAYOUT_ROTATION_TOLERANCE_DEG = 1e-8
FIXTURES = {
    'Leg7_HeadTargetContour': 'Leg7HeadTargetContour',
    'BodyStand_QueryShell': 'BeholderBodyStandQuery',
    'Leg7_ObstacleCube_01': 'Leg7StandObstacle',
    'Leg7_ObstacleCube_02': 'Leg7StandObstacle',
}


def require_same_layout(before, after):
    """Only the editor-to-PIE rotation comparison has a tolerance."""
    if before.keys() != after.keys():
        raise RuntimeError('Editor and PIE fixture inventories differ')
    for key, (p, q, s) in before.items():
        pp, qq, ss = after[key]
        qn, qqn = math.hypot(*q), math.hypot(*qq)
        if not all(math.isfinite(n) and n > 0 for n in (qn, qqn)):
            raise RuntimeError(f'Invalid fixture rotation: {key}')
        a, b = tuple(x/qn for x in q), tuple(x/qqn for x in qq)
        chord = min(math.dist(a, b), math.dist(a, tuple(-x for x in b)))
        angle = math.degrees(4 * math.asin(min(1., chord/2)))
        if p != pp or s != ss or angle > LAYOUT_ROTATION_TOLERANCE_DEG:
            raise RuntimeError(f'Fixture {key}: position delta={math.dist(p, pp):.12g} cm, '
                               f'rotation delta={angle:.12g} deg, scale delta={math.dist(s, ss):.12g}')


def run(folder, *, plan_only=False, identify_base_block=False, early_diagonals=False, multi_detour=False,
        bounds_detour=False, bounds_roundtrip=False):
    import unreal as u
    from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz
    from beholder_point_chain_unreal_track import _read_points

    api = runpy.run_path(str(folder / 'beholder_point_chain_body_visual_stand.py'))
    console = runpy.run_path(str(folder / 'beholder_leg7_route_console.py'))
    adapter = (runpy.run_path(str(folder / 'beholder_point_chain_unreal_extension.py'))
               if identify_base_block or bounds_detour or bounds_roundtrip else None)
    base, name = api['BASE'], api['EYE_MAP']
    pie_path = base + 'UEDPIE_0_' + name + '.' + name
    ed = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    ls = u.get_editor_subsystem(u.LevelEditorSubsystem)
    assert ed.get_game_world() is None and not ls.is_in_play_in_editor()
    assert ed.get_editor_world().get_path_name() == base + name + '.' + name
    mark = 'BEHOLDER_LEG7_LAYOUT_PLAN_ONLY_ONCE' if plan_only else 'BEHOLDER_LEG7_LAYOUT_ROUTE_ONCE'
    if identify_base_block:
        mark = 'BEHOLDER_LEG7_LAYOUT_BLOCKED_PART_ONCE'
    if early_diagonals:
        if not plan_only or identify_base_block:
            raise ValueError('Early-diagonal diagnostic requires plan-only mode')
        mark = 'BEHOLDER_LEG7_EARLY_DIAGONALS_ONCE'
    if multi_detour:
        if not plan_only or identify_base_block or early_diagonals:
            raise ValueError('Two-knot diagnostic requires its own plan-only run')
        mark = 'BEHOLDER_LEG7_MULTI_DETOUR_ONCE'
    if bounds_detour:
        if not plan_only or identify_base_block or early_diagonals or multi_detour:
            raise ValueError('Bounds diagnostic requires its own plan-only run')
        mark = 'BEHOLDER_LEG7_BOUNDS_DETOUR_ONCE'
    if bounds_roundtrip:
        if plan_only or identify_base_block or early_diagonals or multi_detour or bounds_detour:
            raise ValueError('Bounds round trip requires its own execution scope')
        mark = 'BEHOLDER_LEG7_BOUNDS_ROUNDTRIP_ONCE'
    phase, steps, return_steps, owned = 'readiness', 0, 0, False

    def fixtures(actors):
        found, layout = {}, {}
        for actor in actors:
            label = actor.get_actor_label()
            if label not in FIXTURES:
                continue
            assert label not in found and isinstance(actor, u.StaticMeshActor)
            assert actor.actor_has_tag(u.Name(FIXTURES[label]))
            component = actor.get_editor_property('static_mesh_component')
            assert component.get_owner() == actor
            if label == 'Leg7_HeadTargetContour':
                assert component.get_collision_enabled() == u.CollisionEnabled.NO_COLLISION
            else:
                assert component.get_collision_object_type() == u.CollisionChannel.ECC_WORLD_STATIC
                assert component.get_collision_enabled() in (u.CollisionEnabled.QUERY_ONLY,
                                                             u.CollisionEnabled.QUERY_AND_PHYSICS)
            found[label] = actor
            layout[label, 'actor'] = _transform_signature(actor.get_actor_transform())
            layout[label, 'mesh'] = _transform_signature(component.get_world_transform())
        assert found.keys() == FIXTURES.keys(), tuple(found)
        return found, layout

    _, baseline = fixtures(u.get_editor_subsystem(u.EditorActorSubsystem).get_all_level_actors())
    deadline = time.monotonic() + 30

    def check(world):
        nonlocal phase, steps, return_steps
        phase = 'fixture comparison'

        def live():
            assert ed.get_game_world() == world
            return fixtures(u.GameplayStatics.get_all_actors_of_class(world, u.StaticMeshActor))

        actors, initial = live()
        require_same_layout(baseline, initial)

        def unchanged():
            assert live() == (actors, initial), 'Fixture changed inside PIE'

        target = actors['Leg7_HeadTargetContour']
        leg, = u.GameplayStatics.get_all_actors_of_class(world, u.load_class(None, api['EYE_LEG']))
        goal = target.get_actor_transform()
        phase = 'seated start'
        api['run']('init')
        assert getattr(sys, api['SESSION'])[4] == 40
        unchanged()
        seated = (True, 11, api['POSES'][40])
        assert _read_points(leg) == seated
        phase = 'plan_head'
        unchanged()
        if identify_base_block:
            phase = 'base route blocker diagnostic'
            reports = []
            result = adapter['search_head_contour_leg7'](
                leg, world, axial_prefix_cm=100., lateral_offsets_cm=(), max_preflights=1,
                max_joint_bend_degrees=178., report_first_block=lambda *args: reports.append(args),
            )
            unchanged()
            assert _read_points(leg) == seated
            u.log(f'{mark}: PLAN status={result.status} attempts={result.attempts}')
            if not reports:
                u.log(f'{mark}: NO_CONFIRMED_BLOCK extension_steps=0')
                return
            (offset, index, part, hits), = reports
            assert offset == (0., 0.) and result.track is None
            u.log(f'{mark}: BLOCKED edge={index}->{index-1} '
                  f'part={"eye" if part == -1 else f"section[{part}]"} extension_steps=0')
            if hits is not None:
                u.log(f'{mark}: EYE_ENVELOPE_HITS {hits!r}')
            return
        params = ('100', '60', '9', '0.30') if early_diagonals else ('100', '60', '5')
        if bounds_roundtrip:
            phase = 'bounds round-trip planning'
            session = adapter['Leg7StandRouteSession'](
                leg, world, axial_prefix_cm=100., lateral_offsets_cm=(), max_preflights=17,
                max_joint_bend_degrees=178., bounds_padding_cm=2.,
            )
        elif bounds_detour:
            phase = 'bounds diagnosis'
            result = adapter['search_head_contour_leg7'](
                leg, world, axial_prefix_cm=100., lateral_offsets_cm=(), max_preflights=17,
                max_joint_bend_degrees=178., bounds_padding_cm=2.,
                report_bounds=lambda labels, data: u.log(f'{mark}: BOUNDS order={labels!r} {data!r}'),
                report_geometry=lambda label, reason, details: u.log(
                    f'{mark}: GEOMETRY candidate={label!r} reason={reason} {details!r}'),
            )
            unchanged()
            assert _read_points(leg) == seated
            u.log(f'{mark}: PLAN status={result.status} attempts={result.attempts} extension_steps=0')
            return
        elif multi_detour:
            console['run']('plan_head_multi', '100', '60', '17')
        else:
            console['run']('plan_head', *params)
        if not bounds_roundtrip:
            session = getattr(sys, console['SESSION'])[1]
        unchanged()
        assert _read_points(leg) == seated
        result = session.search_result
        u.log(f'{mark}: PLAN status={result.status} attempts={result.attempts}')
        if session.status == 'unavailable':
            assert result.track is None
            u.log(f'{mark}: HOLD extension_steps=0')
            return
        assert session.status == 'extension_ready'
        if bounds_roundtrip:
            phase = 'confirm expected bypass'
            assert result.status == 'selected' and result.attempts[0] == ((0., 0.), (False, 6, 30))
            approved = tuple(label for label, reply in result.attempts if reply == (True, 0, -1))
            assert len(approved) == 1 and approved[0].startswith('box_profile_1:')
            assert result.track.point_count == 11 and result.track.pose_count == 41
        if plan_only:
            assert result.track is not None and session.last_verified_pose_index == result.track.pose_count - 1
            u.log(f'{mark}: PASS pose_count={result.track.pose_count} extension_steps=0')
            return
        count = session.last_verified_pose_index
        assert 1 <= count <= 40
        for i in range(count, 0, -1):
            phase = f'extension {i}->{i-1}'
            unchanged()
            step = session.step_extension() if bounds_roundtrip else console['run']('out')
            unchanged()
            if step == (False, i) and session.status == 'extension_blocked':
                assert session.last_verified_pose_index == i
                u.log(f'{mark}: HOLD index={i} extension_steps={steps}')
                return
            assert step == (True, i-1), step
            steps += 1
        phase = 'final readback'
        assert session.status == 'extended'
        mount = leg.get_editor_property('HeadMount').get_world_transform()
        pos = math.dist(_xyz(mount.translation), _xyz(goal.translation))
        axis = math.dist(_xyz(u.MathLibrary.quat_rotate_vector(mount.rotation, u.Vector(0, 0, 1))),
                         _xyz(u.MathLibrary.quat_rotate_vector(goal.rotation, u.Vector(1, 0, 0))))
        assert pos < .001 and axis < 1e-6, (pos, axis)
        if not bounds_roundtrip:
            u.log(f'{mark}: PASS extension_steps={steps} center_error_cm={pos} axis_error={axis}')
            return
        u.log(f'{mark}: EXTENDED extension_steps={steps} center_error_cm={pos} axis_error={axis}')
        phase = 'fresh return preflight'
        unchanged()
        checked = session.request_return()
        unchanged()
        u.log(f'{mark}: RETURN_CHECK status={checked.status} blueprint={checked.blueprint_result} return_steps=0')
        if checked.status != 'passed':
            assert checked.status == 'rejected' and session.status == 'return_blocked'
            return
        assert session.status == 'return_ready' and checked.blueprint_result == (True, 0, -1)
        assert checked.track == result.track and session.last_verified_pose_index == 0
        for i in range(count):
            phase = f'return {i}->{i+1}'
            unchanged()
            step = session.step_return()
            unchanged()
            if step == (False, i) and session.status == 'return_blocked':
                assert session.last_verified_pose_index == i
                u.log(f'{mark}: HOLD return_index={i} extension_steps={steps} return_steps={return_steps}')
                return
            assert step == (True, i+1) and session.last_verified_pose_index == i+1, step
            return_steps += 1
        phase = 'seated return readback'
        assert session.status == 'seated' and _read_points(leg) == seated
        session.verify_status_snapshot()
        u.log(f'{mark}: PASS extension_steps={steps} return_steps={return_steps} exact_seated=True')

    def tick(_dt):
        try:
            if time.monotonic() > deadline:
                raise RuntimeError('PIE readiness timeout')
            world = ed.get_game_world()
            if not world:
                return
            assert world.get_path_name() == pie_path
            gs = u.GameplayStatics.get_game_state(world)
            if not gs or not gs.has_begun_play() or u.GameplayStatics.get_time_seconds(world) < 1.:
                return
            sys.path.insert(0, str(folder))
            try:
                check(world)
            finally:
                sys.path.remove(str(folder))
        except Exception:
            u.log_error(f'{mark}: STOP phase={phase} extension_steps={steps} return_steps={return_steps}\n'
                        f'{traceback.format_exc()}')
        u.unregister_slate_post_tick_callback(handle)
        world = ed.get_game_world()
        if owned and world and world.get_path_name() == pie_path and ls.is_in_play_in_editor():
            for key in (api['SESSION'], console['SESSION']):
                saved = getattr(sys, key, None)
                if saved and saved[0] == world:
                    delattr(sys, key)
            ls.editor_request_end_play()
            u.log(mark + ': END_REQUESTED')

    handle = u.register_slate_post_tick_callback(tick)
    try:
        ls.editor_request_begin_play()
        owned = True
        u.log(mark + ': BEGIN_REQUESTED')
    except Exception:
        u.unregister_slate_post_tick_callback(handle)
        raise


if __name__ == '__main__':
    folder = Path(__file__).resolve().parent
    sys.path.insert(0, str(folder))
    try:
        run(folder)
    finally:
        sys.path.remove(str(folder))

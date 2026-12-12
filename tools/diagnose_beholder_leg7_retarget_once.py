"""Check A→B once on an explicitly supplied, temporary PIE fixture; never step to B."""
from pathlib import Path


WORLD = '/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson'
BODY_CLASS = ('/Game/BeholderPrototype/PointChain/BodyStand/'
              'BP_BeholderBody_Leg7ZControl.BP_BeholderBody_Leg7ZControl_C')
TAG = 'Leg7RetargetFixture'
A_INDEX = 8
B_CENTER = (720., 80., 30.)
B_FORWARD = (.8, .6, 0.)
ANGLE_LIMIT = 178.


def run(fixture):
    import unreal as u
    from beholder_leg7_z_contour_candidate import build_z_retarget_candidates
    from beholder_point_chain_contact_sensor_probe import _transform_signature
    from beholder_point_chain_unreal_track import (
        _directed_preflight_output_values, _read_points, _step_output_values, prototype_obstacle_object_types,
    )

    editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    world = editor.get_game_world()
    if (not world or world.get_path_name() != WORLD or fixture.get_world() != world
            or fixture.get_class().get_path_name() != BODY_CLASS or not fixture.actor_has_tag(u.Name(TAG))
            or fixture.get_actor_label() != TAG or fixture.actor_has_tag(u.Name('Leg7ThirdPersonWorking'))):
        raise RuntimeError('Expected the separately spawned Leg7RetargetFixture, not the working body')
    game_state = u.GameplayStatics.get_game_state(world)
    if not game_state or not game_state.has_begun_play() or u.GameplayStatics.is_game_paused(world):
        raise RuntimeError('PIE must be running and unpaused')
    slot = fixture.get_editor_property('Leg7')
    leg = slot.get_editor_property('child_actor')
    shell = fixture.get_editor_property('BodyShell')
    root = leg.get_editor_property('LegRoot')
    if (slot.get_owner() != fixture or leg.get_parent_component() != slot or shell.get_owner() != fixture
            or leg.get_editor_property('BodyQueryShell') != shell):
        raise RuntimeError('Unexpected Leg7 ownership or query-shell binding')
    n, cap = leg.get_editor_property('RuntimePointCount'), leg.get_editor_property('RuntimeMaxLength')
    if (n, cap) != (11, 100.):
        raise RuntimeError('Unexpected fixture geometry')
    frame = tuple(_transform_signature(c.get_world_transform()) for c in (slot, root, shell))

    def require_pose(expected):
        if (editor.get_game_world() != world or leg.get_editor_property('BodyQueryShell') != shell
                or tuple(_transform_signature(c.get_world_transform()) for c in (slot, root, shell)) != frame
                or fixture.get_editor_property('Leg7ZRunning') or fixture.get_editor_property('Leg7ZOwnsPose')
                or _read_points(leg) != (True, n, expected)):
            raise RuntimeError('Fixture or published pose changed unexpectedly')

    types = list(prototype_obstacle_object_types())
    if len(types) != 2:
        raise RuntimeError('Unexpected collision object query types')

    def check(track, index, reverse):
        raw = leg.call_method('PreflightDirectedSocketRetractionTrack', (track, index, reverse, types, ANGLE_LIMIT))
        return _directed_preflight_output_values(u, raw, track, types)

    stock = tuple(tuple((float(max(0, 100*i-25*k)), 0., 0.) for i in range(n)) for k in range(A_INDEX+1))
    require_pose(stock[0])
    to_a = [u.Vector(*p) for pose in stock for p in pose]
    first = check(to_a, 0, False)
    require_pose(stock[0])
    if first != (True, 0, -1):
        raise RuntimeError(f'Control route to A refused: {first!r}; no motion sent')
    for i in range(A_INDEX):
        require_pose(stock[i])
        raw = leg.call_method('StepBendCheckedSocketRetractionTrack', (to_a, i, False, types, ANGLE_LIMIT))
        if _step_output_values(u, raw, to_a, types) != (True, i+1):
            raise RuntimeError(f'Control step to A refused at {i}; no retry')
        require_pose(stock[i+1])

    start = stock[-1]
    result = build_z_retarget_candidates(current_points=start, point_count=n, section_limit_cm=cap,
                                         target_center_cm=B_CENTER, target_forward=B_FORWARD,
                                         max_joint_bend_degrees=ANGLE_LIMIT)
    if result.status != 'candidates_ready' or not result.tracks:
        raise RuntimeError(f'No geometry candidate to B: {result.status}; no retry')
    candidate = result.tracks[0]  # B query budget: exactly one candidate.
    if candidate.points[-n:] != start or candidate.points[n-1] != B_CENTER:
        raise RuntimeError('B candidate does not match A and B')
    require_pose(start)
    reply = check([u.Vector(*p) for p in candidate.points], candidate.pose_count-1, True)
    require_pose(start)
    return dict(a_steps=A_INDEX, a_tip=start[-1], b_center=B_CENTER,
                b_candidate_queries=1, b_preflight=reply, b_steps=0, stayed_at_a=True)


if __name__ == '__main__':
    raise RuntimeError(f'Load {Path(__file__).name} as an adapter and pass the exact temporary fixture to run()')

"""Guarded Leg7 queries and explicitly stepped eye-stand route sessions."""
from dataclasses import dataclass
import math
from pathlib import Path
import re
import runpy

from beholder_point_chain import _number
from beholder_leg7_input_admission import admit_leg7_input_route
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, SOCKET_ORIGIN
from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz
from beholder_point_chain_extension_search import (
    ExtensionSearchResult, MODEL_MAX_JOINT_BEND_DEGREES, prepare_extension_return, search_extension,
)
from beholder_point_chain_unreal_track import (
    _directed_preflight_output_values, _owned_sections, _read_points, _step_output_values,
    prototype_obstacle_object_types,
)


BASE = '/Game/BeholderPrototype/PointChain/BodyStand/'
MAP = 'Lvl_BeholderLeg7EyeStand'
INTEGRATION_MAP = 'Lvl_BeholderBodyLeg7Integration'
INTEGRATION_BODY = BASE + 'BP_BeholderBody_Leg7Integration.BP_BeholderBody_Leg7Integration_C'
THIRD_PERSON_BASE = '/Game/ThirdPerson/'
THIRD_PERSON_MAP = 'Lvl_ThirdPerson'
THIRD_PERSON_BODY_TAG = 'Leg7ThirdPersonWorking'
LEG_CLASS = BASE + 'BP_BeholderPointLeg_Leg7Eye.BP_BeholderPointLeg_Leg7Eye_C'
SHELL_MESH = BASE + 'SM_BeholderBodyStandQuery.SM_BeholderBodyStandQuery'
HEAD_TARGET_TAG = 'Leg7HeadTargetContour'


def _stand_snapshot(leg, expected_world, *, seated, integration_body=None):
    import unreal as u

    ed = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    working_level = (integration_body is not None and
                     integration_body.actor_has_tag(u.Name(THIRD_PERSON_BODY_TAG)))
    map_name = THIRD_PERSON_MAP if working_level else MAP if integration_body is None else INTEGRATION_MAP
    map_base = THIRD_PERSON_BASE if working_level else BASE

    def require_world():
        if (expected_world is None or ed.get_game_world() != expected_world
                or not re.fullmatch(re.escape(map_base) + r'UEDPIE_\d+_' + map_name + r'\.' + map_name,
                                    expected_world.get_path_name())
                or leg is None or leg.get_world() != expected_world
                or leg.get_class().get_path_name() != LEG_CLASS):
            raise ValueError(f'Expected Leg7 on {map_name} in the active PIE world')

    require_world()
    cls = u.load_class(None, LEG_CLASS)
    if not cls or tuple(u.GameplayStatics.get_all_actors_of_class(expected_world, cls)) != (leg,):
        raise ValueError('Expected the unique Leg7 stand actor')
    shell = leg.get_editor_property('BodyQueryShell')
    root, mount, proxy, rim, eye = (leg.get_editor_property(key) for key in
                                   ('LegRoot', 'HeadMount', 'TrialEyeSphere',
                                    'TrialSocketRim', 'GameplayEyeCollision'))
    if not isinstance(shell, u.StaticMeshComponent) or not all((root, mount, proxy, rim, eye)):
        raise ValueError('Missing stand query components')
    owner = shell.get_owner()
    slot = None
    if integration_body is None:
        if (not isinstance(owner, u.StaticMeshActor) or owner.get_world() != expected_world
                or not owner.actor_has_tag(u.Name('BeholderBodyStandQuery'))
                or owner.get_editor_property('static_mesh_component') != shell):
            raise ValueError('Unexpected query shell owner')
    else:
        if (owner is None or owner != integration_body or owner.get_world() != expected_world
                or owner.get_class().get_path_name() != INTEGRATION_BODY
                or not owner.actor_has_tag(u.Name('BeholderLeg7Integration'))):
            raise ValueError('Unexpected integration body or query shell owner')
        slot = owner.get_editor_property('Leg7')
    sections = _owned_sections(leg, expected_world)
    n = len(sections) + 1
    caps = tuple(s.get_editor_property('RuntimeMaxLength') for s in sections)
    if not caps or any(cap != caps[0] for cap in caps):
        raise ValueError('Expected the common initialized section length limit')
    cylinders = tuple(s.get_editor_property('Cylinder') for s in sections)
    sensors = tuple(s.get_editor_property('ContactCylinder') for s in sections)
    no_collision = u.CollisionEnabled.NO_COLLISION

    def snapshot():
        require_world()
        if integration_body is not None and (
                not slot or owner.get_world() != expected_world
                or not owner.actor_has_tag(u.Name('BeholderLeg7Integration'))
                or (working_level and not owner.actor_has_tag(u.Name(THIRD_PERSON_BODY_TAG)))
                or owner.get_editor_property('Leg7') != slot or slot.get_owner() != owner
                or slot.get_editor_property('child_actor') != leg or leg.get_parent_component() != slot
                or owner.get_editor_property('BodyShell') != shell):
            raise RuntimeError('Integrated Leg7 slot or shell binding changed')
        mesh = shell.get_editor_property('static_mesh')
        if (leg.get_editor_property('BodyQueryShell') != shell or shell.get_owner() != owner
                or not mesh or mesh.get_path_name() != SHELL_MESH
                or shell.get_collision_enabled() != u.CollisionEnabled.QUERY_ONLY
                or shell.get_collision_object_type() != u.CollisionChannel.ECC_WORLD_STATIC
                or leg.call_method('HasBodyStandQueryShell', ()) is not True
                or tuple(leg.get_editor_property(k) for k in ('LegRoot', 'HeadMount', 'TrialEyeSphere',
                                                            'TrialSocketRim', 'GameplayEyeCollision'))
                != (root, mount, proxy, rim, eye)
                or any(c.get_owner() != leg for c in (root, mount, proxy, rim, eye))
                or _owned_sections(leg, expected_world) != sections
                or tuple(s.get_editor_property('Cylinder') for s in sections) != cylinders
                or tuple(s.get_editor_property('ContactCylinder') for s in sections) != sensors
                or rim.get_collision_enabled() != no_collision or proxy.get_collision_enabled() != no_collision
                or eye.get_attach_parent() != mount or proxy.get_attach_parent() != mount
                or eye.get_collision_enabled() != u.CollisionEnabled.QUERY_ONLY
                or eye.get_collision_object_type() != u.CollisionChannel.ECC_WORLD_DYNAMIC):
            raise RuntimeError('Stand query geometry changed or does not match the fixture')
        root_tf, mount_tf = root.get_world_transform(), mount.get_world_transform()
        ready, count, points = _read_points(leg)
        if not ready or count != n or len(points) != n:
            raise RuntimeError('Missing published Leg7 pose')
        lengths = tuple(s.get_editor_property('CurrentLength') for s in sections)
        visible = tuple(c.is_visible() for c in cylinders)
        modes = tuple(c.get_collision_enabled() for c in (*cylinders, *sensors))
        tip = root_tf.transform_location(u.Vector(*points[-1]))
        if (math.dist(_xyz(eye.get_world_location()), _xyz(tip)) >= .001
                or abs(eye.get_scaled_sphere_radius() - 6.25) >= .0001
                or tuple(s.get_editor_property('RuntimeMaxLength') for s in sections) != caps
                or points[0] != SOCKET_ORIGIN):
            raise RuntimeError('Published pose or eye geometry does not match the stand')
        if seated or points == (SOCKET_ORIGIN,)*n:
            radial = u.MathLibrary.quat_rotate_vector(root_tf.rotation, u.Vector(1, 0, 0))
            facing = u.MathLibrary.quat_rotate_vector(mount_tf.rotation, u.Vector(0, 0, 1))
            if (points != (SOCKET_ORIGIN,)*n or math.dist(_xyz(radial), _xyz(facing)) >= 1e-6
                    or any(lengths) or any(visible) or any(mode != no_collision for mode in modes)):
                raise RuntimeError('Expected the exact seated pose with the eye facing outward')
        frame = tuple(_transform_signature(c.get_world_transform()) for c in
                      (root, shell, mount, proxy, rim, eye, *cylinders, *sensors))
        if slot is not None:
            frame += (_transform_signature(slot.get_world_transform()),
                      _transform_signature(owner.get_actor_transform()))
        return (points, lengths, visible, modes,
                 tuple(s.get_editor_property('RuntimeDiameter') for s in sections),
                 frame)

    return n, caps[0], snapshot


def _preflight(leg, track, *, reverse, limit, unchanged):
    import unreal as u

    vectors = [u.Vector(*p) for p in track.points]
    types = list(prototype_obstacle_object_types())
    unchanged()
    try:
        raw = leg.call_method('PreflightDirectedSocketRetractionTrack', (
            vectors, track.pose_count-1 if reverse else 0, reverse, types, limit,
        ))
    finally:
        unchanged()
    return _directed_preflight_output_values(u, raw, vectors, types)


def preflight_integrated_leg7_input_route(world, body, track, *, max_joint_bend_degrees):
    """Admit supplied points on the seated integration stand, without installing a route."""
    import unreal as u

    editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    if (world is None or editor.get_game_world() != world or body is None or body.get_world() != world
            or not re.fullmatch(re.escape(BASE) + r'UEDPIE_\d+_' + INTEGRATION_MAP + r'\.' + INTEGRATION_MAP,
                                world.get_path_name())
            or body.get_class().get_path_name() != INTEGRATION_BODY
            or not body.actor_has_tag(u.Name('BeholderLeg7Integration'))):
        raise ValueError('Expected the integration body in its active PIE stand')
    slot = body.get_editor_property('Leg7')
    leg = slot.get_editor_property('child_actor') if slot else None
    n, _, snapshot = _stand_snapshot(leg, world, seated=True, integration_body=body)

    def keyboard_state():
        return (body.get_editor_property('Leg7InputCursor'),
                tuple(_xyz(p) for p in body.get_editor_property('Leg7InputTrack')),
                tuple(body.get_editor_property('Leg7InputObjectTypes')))

    initial, keys = snapshot(), keyboard_state()

    def unchanged():
        if snapshot() != initial or keyboard_state() != keys:
            raise RuntimeError('Integration pose, query geometry or K/L state changed during admission')

    def preflight(candidate, index, reverse, limit):
        if reverse is not True or index != candidate.pose_count - 1:
            raise RuntimeError('Expected extension from the seated end of the candidate')
        return _preflight(leg, candidate, reverse=True, limit=limit, unchanged=unchanged)

    return admit_leg7_input_route(track, current_points=initial[0], runtime_point_count=n,
                                 max_joint_bend_degrees=max_joint_bend_degrees, preflight=preflight)


def _identify_rejected_extension_part(leg, track, failure, *, unchanged):
    """Read the first rejected part of one hypothetical edge, without motion."""
    import unreal as u

    passed, stage, index = failure
    if passed or stage != 6 or not 1 <= index < track.pose_count:
        raise ValueError('Expected a confirmed blocked extension transition')
    n = track.point_count
    # Unreal keeps imports across Play sessions; load the diagnostic decoder
    # from disk without replacing the module used by other editor scripts.
    decoder = runpy.run_path(str(Path(__file__).with_name('beholder_point_chain_unreal_track.py')))[
        '_transition_clearance_output_values']
    starts = [u.Vector(*p) for p in track.points[index*n:(index+1)*n]]
    ends = [u.Vector(*p) for p in track.points[(index-1)*n:index*n]]
    types = list(prototype_obstacle_object_types())
    unchanged()
    try:
        raw = leg.call_method('CheckSocketTransitionClearanceStatus', (starts, ends, types))
    finally:
        unchanged()
    status, part = decoder(u, raw, starts, ends, types)
    if status != 2:
        raise RuntimeError(f'Confirmed block did not reproduce on edge {index}->{index-1}: {(status, part)}')
    hits = _read_eye_envelope_hits(leg, starts[-1], ends[-1], types, unchanged=unchanged) if part == -1 else None
    return index, part, hits


def _read_eye_envelope_hits(leg, start, end, types, *, unchanged):
    """Inspect components in the blocked eye envelope, not physical contacts."""
    import unreal as u

    unchanged()
    proxy = leg.get_editor_property('TrialEyeSphere')
    own_eye = leg.get_editor_property('GameplayEyeCollision')
    tf = leg.get_actor_transform()
    a, b = tf.transform_location(start), tf.transform_location(end)
    delta = b - a
    length = math.hypot(*_xyz(delta))
    # Match the eye branch of the eye-stand Blueprint's QueryWorldMotionEnvelope.
    radius = proxy.get_scaled_sphere_radius() + .05
    try:
        if length <= .001:
            raw = u.SystemLibrary.sphere_overlap_components(leg, a, radius + length, types, None, [])
        else:
            rotation = u.MathLibrary.make_rot_from_z(delta * (1. / length))
            raw = u.SystemLibrary.capsule_overlap_components_with_orientation(
                leg, (a + b) * .5, radius, radius + length * .5, rotation, types, None, [],
            )
    finally:
        unchanged()
    if raw is None:
        components = ()
    elif isinstance(raw, u.Array):
        components = tuple(raw)
    elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
          and isinstance(raw[1], (u.Array, tuple, list)) and raw[0] == bool(len(raw[1]))):
        components = tuple(raw[1])
    else:
        raise RuntimeError('Ambiguous eye overlap result')
    if any(not isinstance(c, u.PrimitiveComponent) or c.get_world() != leg.get_world() for c in components):
        raise RuntimeError('Invalid component in eye overlap result')
    external = [c for c in components if c != own_eye]
    if not external:
        raise RuntimeError('Eye block did not reproduce with a named external component')
    return tuple(sorted((c.get_owner().get_actor_label(), c.get_path_name()) for c in external))


def search_seated_leg7(leg, expected_world, *, goal_x_cm, axial_prefix_cm,
                       lateral_offsets_cm, max_preflights,
                       max_joint_bend_degrees=MODEL_MAX_JOINT_BEND_DEGREES):
    """Return the first verified candidate or hold; never call a pose setter."""
    n, cap, snapshot = _stand_snapshot(leg, expected_world, seated=True)
    initial = snapshot()

    def unchanged():
        if snapshot() != initial:
            raise RuntimeError('Fixture changed during the search')

    def preflight(track):
        return _preflight(leg, track, reverse=True, limit=max_joint_bend_degrees, unchanged=unchanged)

    result = search_extension(point_count=n, max_section_length_cm=cap,
                              goal_x_cm=goal_x_cm, axial_prefix_cm=axial_prefix_cm,
                              max_joint_bend_degrees=max_joint_bend_degrees,
                              lateral_offsets_cm=lateral_offsets_cm,
                              max_preflights=max_preflights, preflight=preflight)
    unchanged()
    return result


@dataclass(frozen=True)
class ReturnPreflightResult:
    status: str
    track: BlueprintRetractionTrack | None
    blueprint_result: tuple[bool, int, int] | None


def _head_target(expected_world):
    import unreal as u

    targets = [a for a in u.GameplayStatics.get_all_actors_of_class(expected_world, u.StaticMeshActor)
               if a.actor_has_tag(u.Name(HEAD_TARGET_TAG))]
    if len(targets) != 1:
        raise ValueError('Expected one Leg7_HeadTargetContour actor on the stand')
    target = targets[0]
    component = target.get_editor_property('static_mesh_component')
    if (target.get_world() != expected_world or not component
            or component.get_collision_enabled() != u.CollisionEnabled.NO_COLLISION):
        raise ValueError('The head target contour must not participate in collision')
    return target, component


def search_head_contour_leg7(leg, expected_world, *, axial_prefix_cm, lateral_offsets_cm,
                             max_preflights, max_joint_bend_degrees, report_first_block=None,
                             detour_peak_fraction=.5, multi_detour=False, bounds_padding_cm=None,
                             report_bounds=None, report_geometry=None, integration_body=None):
    """Check routes to the movable, noncolliding target's center and +X axis."""
    import unreal as u

    # Load the current candidate generator without rewriting Unreal's shared import cache.
    head = runpy.run_path(str(Path(__file__).with_name('beholder_point_chain_head_target.py')))
    propose = head['propose_head_target_track']
    distance_error = head['HeadTargetDistanceError']
    score = head['head_target_track_score']
    n, cap, snapshot = _stand_snapshot(leg, expected_world, seated=True, integration_body=integration_body)
    initial = snapshot()
    if report_bounds is not None and (bounds_padding_cm is None or not callable(report_bounds)):
        raise ValueError('A bounds diagnostic reporter requires bounds mode')
    if report_geometry is not None and not callable(report_geometry):
        raise ValueError('Expected a callable geometry diagnostic reporter')
    target, component = _head_target(expected_world)
    target_tf = target.get_actor_transform()
    target_signature = _transform_signature(target_tf)
    root_tf = leg.get_editor_property('LegRoot').get_world_transform()
    forward = u.MathLibrary.quat_rotate_vector(target_tf.rotation, u.Vector(1, 0, 0))
    center = _xyz(u.MathLibrary.inverse_transform_location(root_tf, target_tf.translation))
    end = _xyz(u.MathLibrary.inverse_transform_location(root_tf, target_tf.translation + forward))
    axis = tuple(b-a for a,b in zip(center, end))
    size = math.hypot(*axis)
    if not math.isfinite(size) or size <= 0.:
        raise ValueError('Invalid target axis')
    direction = tuple(v/size for v in axis)
    obstacles = ()
    obstacle_snapshot = ()
    if bounds_padding_cm is not None:
        obstacles = tuple(sorted((a for a in u.GameplayStatics.get_all_actors_of_class(expected_world, u.StaticMeshActor)
                                 if a.actor_has_tag(u.Name('Leg7StandObstacle'))), key=lambda a: a.get_path_name()))
        if not 1 <= len(obstacles) <= 2:
            raise ValueError('Bounds search requires one or two Leg7StandObstacle actors')

        def snapshot_obstacles():
            rows = []
            for actor in obstacles:
                component = actor.get_editor_property('static_mesh_component')
                if (actor.get_world() != expected_world or not actor.actor_has_tag(u.Name('Leg7StandObstacle'))
                        or not component or component.get_collision_enabled() not in (
                            u.CollisionEnabled.QUERY_ONLY, u.CollisionEnabled.QUERY_AND_PHYSICS)
                        or component.get_collision_object_type() != u.CollisionChannel.ECC_WORLD_STATIC):
                    raise RuntimeError('Bounds search obstacle changed or is not query-enabled WorldStatic')
                mesh = component.get_editor_property('static_mesh')
                if mesh is None:
                    raise RuntimeError('Bounds search obstacle has no static mesh')
                lower, upper = component.get_local_bounds()
                rows.append((component, mesh, _transform_signature(component.get_world_transform()),
                             _xyz(lower), _xyz(upper)))
            return tuple(rows)

        obstacle_snapshot = snapshot_obstacles()

    def unchanged():
        if (snapshot() != initial or target.get_world() != expected_world
                or _transform_signature(target.get_actor_transform()) != target_signature
                or target.get_editor_property('static_mesh_component') != component
                or component.get_collision_enabled() != u.CollisionEnabled.NO_COLLISION):
            raise RuntimeError('Leg or noncolliding target changed during planning')
        if obstacles and snapshot_obstacles() != obstacle_snapshot:
            raise RuntimeError('Obstacle bounds changed during planning')

    unchanged()
    if not isinstance(lateral_offsets_cm, (tuple, list)) or len(lateral_offsets_cm) > 8:
        raise ValueError('Supply at most eight detour magnitudes')
    offsets = tuple(_number(x, 'head target detour magnitude') for x in lateral_offsets_cm)
    if any(x <= 0. for x in offsets) or any(a >= b for a,b in zip(offsets, offsets[1:])):
        raise ValueError('Detour magnitudes must be positive and increasing')
    if type(max_preflights) is not int or not 1 <= max_preflights <= 33:
        raise ValueError('Invalid preflight budget')
    if type(multi_detour) is not bool or (multi_detour and detour_peak_fraction != .5):
        raise ValueError('Two-knot search does not take a single-peak setting')
    if obstacles and (offsets or multi_detour or detour_peak_fraction != .5):
        raise ValueError('Bounds search does not take fixed offset settings')
    variants = [((0., 0.), {})]
    if obstacles:
        boxes = []
        for obstacle_component, _, signature, lower, upper in obstacle_snapshot:
            mesh_tf = obstacle_component.get_world_transform()
            if _transform_signature(mesh_tf) != signature:
                raise RuntimeError('Obstacle transform changed before bounds projection')
            # Keep both point transforms: a composed TRS can lose information with nonuniform scale.
            boxes.append(head['project_mesh_corners_to_leg'](
                lower, upper, mesh_to_leg=lambda p, tf=mesh_tf: _xyz(u.MathLibrary.inverse_transform_location(
                    root_tf, tf.transform_location(u.Vector(*p)))),
            ))
        radius = leg.get_editor_property('TrialEyeSphere').get_unscaled_sphere_radius()
        pad = _number(bounds_padding_cm, 'additional local bounds clearance')
        if pad < 0.:
            raise ValueError('Additional bounds clearance cannot be negative')
        detours = head['head_target_bounds_detours'](
            target_center_cm=center, target_forward=direction, axial_prefix_cm=axial_prefix_cm,
            max_section_length_cm=cap, obstacle_corners_cm=boxes, padding_cm=radius+pad,
            report=(lambda data: report_bounds(tuple(a.get_actor_label() for a in obstacles),
                                              dict(data, bounds_source='oriented_mesh_sections')))
            if report_bounds is not None else None,
        )
        unchanged()
        variants.extend((f'box_profile_{i}:approach={approach:.4f},knots={len(profile)}',
                         dict(detour_profile=profile, approach_length_cm=approach, linear_detour_profile=True))
                        for i, (approach, profile) in enumerate(detours, start=1))
    for d in offsets:
        cardinal = ((d, 0.), (0., d), (-d, 0.), (0., -d))
        if multi_detour:
            # Cover all four first directions before trying a different second direction.
            for turn in (0, 1, -1, 2):
                for i, first in enumerate(cardinal):
                    pair = first, cardinal[(i+turn)%4]
                    variants.append((pair, dict(detour_offsets_cm=tuple((0., *v) for v in pair))))
        else:
            diagonal = d / math.sqrt(2.)
            directions = (*(cardinal[i] for i in (0, 2, 1, 3)),
                          *((y*diagonal, z*diagonal) for y,z in ((1,1), (1,-1), (-1,1), (-1,-1))))
            variants.extend((v, dict(lateral_offset_cm=(0., *v))) for v in directions)
    attempts, queries = [], 0
    best_track, best_score = None, None
    if report_first_block is not None and not callable(report_first_block):
        raise ValueError('Expected a callable diagnostic reporter')
    for offset, detour in variants:
        if queries == max_preflights:
            status = 'selected' if best_track is not None else 'budget_exhausted'
            return ExtensionSearchResult(status, best_track, tuple(attempts))
        try:
            is_base = offset == (0., 0.)
            track = propose(point_count=n, max_section_length_cm=cap,
                            target_center_cm=center, target_forward=direction,
                            axial_prefix_cm=axial_prefix_cm,
                            detour_peak_fraction=detour_peak_fraction,
                            report_rejection=(lambda reason, details: report_geometry(offset, reason, details))
                            if report_geometry is not None else None,
                            max_joint_bend_degrees=max_joint_bend_degrees, **detour)
        except distance_error:
            return ExtensionSearchResult('distance_unreachable', None, ())
        if track is None:
            if report_geometry is not None:
                unchanged()
            attempts.append((offset, None))
            continue
        result = _preflight(leg, track, reverse=True, limit=max_joint_bend_degrees, unchanged=unchanged)
        queries += 1
        attempts.append((offset, result))
        if result == (True, 0, -1):
            if is_base:
                return ExtensionSearchResult('selected', track, tuple(attempts))
            candidate_score = score(track)
            if best_score is None or candidate_score < best_score:
                best_track, best_score = track, candidate_score
            continue
        if not (result[0] is False and result[1] == 6 and 1 <= result[2] < track.pose_count):
            return ExtensionSearchResult('preflight_unconfirmed', None, tuple(attempts))
        if report_first_block is not None:
            report_first_block(offset, *_identify_rejected_extension_part(leg, track, result, unchanged=unchanged))
            unchanged()
            report_first_block = None
    status = 'selected' if best_track is not None else 'candidates_exhausted'
    return ExtensionSearchResult(status, best_track, tuple(attempts))


def preflight_leg7_return(leg, expected_world, original_track, *, last_verified_pose_index,
                          max_joint_bend_degrees=MODEL_MAX_JOINT_BEND_DEGREES, integration_body=None):
    """One read-only check of the traversed path; never step, retry or replan."""
    limit = _number(max_joint_bend_degrees, 'joint bend limit')
    if not 0. <= limit <= MODEL_MAX_JOINT_BEND_DEGREES:
        raise ValueError('Return bend limit must be in [0, 178] degrees')
    _, _, snapshot = _stand_snapshot(leg, expected_world, seated=False, integration_body=integration_body)
    initial = snapshot()
    candidate = prepare_extension_return(original_track,
                                         last_verified_pose_index=last_verified_pose_index,
                                         current_points=initial[0])

    def unchanged():
        if snapshot() != initial:
            raise RuntimeError('Fixture or published pose changed during return preflight')

    if candidate is None:
        unchanged()
        return ReturnPreflightResult('already_seated', None, None)
    result = _preflight(leg, candidate, reverse=False, limit=limit, unchanged=unchanged)
    if result == (True, 0, -1):
        return ReturnPreflightResult('passed', candidate, result)
    if result[0] or not 1 <= result[1] <= 6:
        raise RuntimeError(f'Unexpected Blueprint return-preflight result: {result}')
    return ReturnPreflightResult('rejected', None, result)


class Leg7StandRouteSession:
    """Manually driven route for exactly one Leg7 in one eye-stand PIE world.

    Preparation never moves the leg. Each step command dispatches at most
    one Blueprint step. No Tick, retry, automatic return or replanning.
    """

    def __init__(self, leg, expected_world, *, goal_x_cm=None, axial_prefix_cm,
                 lateral_offsets_cm, max_preflights,
                 detour_peak_fraction=.5, multi_detour=False, bounds_padding_cm=None,
                 max_joint_bend_degrees=MODEL_MAX_JOINT_BEND_DEGREES, integration_body=None,
                 report_geometry=None):
        if integration_body is not None and goal_x_cm is not None:
            raise ValueError('The integrated route requires a head contour')
        self._leg = leg
        self._world = expected_world
        self._integration_body = integration_body
        self._limit = _number(max_joint_bend_degrees, 'joint bend limit')
        _, _, self._snapshot = _stand_snapshot(leg, expected_world, seated=False, integration_body=integration_body)
        self._verified = self._snapshot()
        self._head_target_snapshot = None
        params = dict(axial_prefix_cm=axial_prefix_cm, lateral_offsets_cm=lateral_offsets_cm,
                      max_preflights=max_preflights, max_joint_bend_degrees=self._limit)
        if goal_x_cm is None:
            self._head_target_snapshot = self._read_head_target()
            self._search = search_head_contour_leg7(leg, expected_world,
                                                    detour_peak_fraction=detour_peak_fraction,
                                                    multi_detour=multi_detour,
                                                     bounds_padding_cm=bounds_padding_cm,
                                                     integration_body=integration_body,
                                                     report_geometry=report_geometry, **params)
            if self._read_head_target() != self._head_target_snapshot:
                raise RuntimeError('Head target changed during the search')
        else:
            self._search = search_seated_leg7(leg, expected_world, goal_x_cm=goal_x_cm, **params)
        self._require_verified()
        self._track = self._search.track
        self._index = None if self._track is None else self._track.pose_count-1
        self._return_track = None
        self._return_index = None
        self._status = 'unavailable' if self._track is None else 'extension_ready'

    @property
    def status(self):
        return self._status

    @property
    def last_verified_pose_index(self):
        """Cursor in the original route, even during return."""
        return self._index

    @property
    def search_result(self):
        return self._search

    def _require_verified(self):
        if self._snapshot() != self._verified:
            raise RuntimeError('Stand pose or geometry no longer matches the last verified command')

    def _read_head_target(self):
        target, component = _head_target(self._world)
        return target, component, _transform_signature(target.get_actor_transform())

    def verify_status_snapshot(self):
        """Check the saved cursor's snapshot without changing session state."""
        self._require_verified()

    def _step(self, track, index, *, reverse, accepted_status):
        import unreal as u

        target = index + (-1 if reverse else 1)
        n = track.point_count
        self._status = 'checking'
        try:
            self._require_verified()
            if (not 0 <= target < track.pose_count
                    or track.points[index*n:(index+1)*n] != self._verified[0]):
                raise RuntimeError('Step cursor does not match the route and published pose')
            vectors = [u.Vector(*point) for point in track.points]
            types = list(prototype_obstacle_object_types())
            raw = self._leg.call_method('StepBendCheckedSocketRetractionTrack', (
                vectors, index, reverse, types, self._limit,
            ))
            result = _step_output_values(u, raw, vectors, types)
            final = self._snapshot()
            if result == (False, index) and final == self._verified:
                self._status = 'extension_blocked' if reverse else 'return_blocked'
                return result
            # The first two transform signatures are the fixed root and shell.
            if (result != (True, target) or final[0] != track.points[target*n:(target+1)*n]
                    or final[-1][:2] != self._verified[-1][:2]):
                raise RuntimeError(f'Unverified Leg7 step result: {result}')
            self._verified = final
            self._index += -1 if reverse else 1
            if not reverse:
                self._return_index = target
            self._status = accepted_status
            return result
        finally:
            if self._status == 'checking':
                self._status = 'faulted'

    def step_extension(self):
        if self._status != 'extension_ready':
            raise RuntimeError(f'Extension step not available: {self._status}')
        if self._head_target_snapshot is not None:
            try:
                self._require_verified()
                if self._read_head_target() != self._head_target_snapshot:
                    raise RuntimeError('Head target moved after planning')
            except (RuntimeError, ValueError):
                self._status = 'extension_blocked'
                raise
        return self._step(self._track, self._index, reverse=True,
                          accepted_status='extended' if self._index == 1 else 'extension_ready')

    def request_return(self):
        if self._status not in ('extension_ready', 'extension_blocked', 'extended'):
            raise RuntimeError(f'Return request not available: {self._status}')
        self._status = 'checking'
        try:
            self._require_verified()
            result = preflight_leg7_return(
                self._leg, self._world, self._track, last_verified_pose_index=self._index,
                max_joint_bend_degrees=self._limit,
                integration_body=self._integration_body,
            )
            self._require_verified()
            self._return_track = result.track
            self._return_index = 0 if result.track is not None else None
            self._status = {'passed': 'return_ready', 'rejected': 'return_blocked',
                            'already_seated': 'seated'}[result.status]
            return result
        finally:
            if self._status == 'checking':
                self._status = 'faulted'

    def step_return(self):
        if self._status != 'return_ready':
            raise RuntimeError(f'Return step not available: {self._status}')
        return self._step(self._return_track, self._return_index, reverse=False,
                          accepted_status='seated' if self._return_index + 2 == self._return_track.pose_count
                          else 'return_ready')

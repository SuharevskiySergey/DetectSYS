"""Read-only extension and return checks for Leg7 on the isolated eye stand."""
from dataclasses import dataclass
import math
import re

from beholder_point_chain import _number
from beholder_point_chain_blueprint_track import BlueprintRetractionTrack, SOCKET_ORIGIN
from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz
from beholder_point_chain_extension_search import (
    ExtensionSearchResult, MODEL_MAX_JOINT_BEND_DEGREES, prepare_extension_return, search_extension,
)
from beholder_point_chain_head_target import HeadTargetDistanceError, propose_head_target_track
from beholder_point_chain_unreal_track import (
    _directed_preflight_output_values, _owned_sections, _read_points, _step_output_values,
    prototype_obstacle_object_types,
)


BASE = '/Game/BeholderPrototype/PointChain/BodyStand/'
MAP = 'Lvl_BeholderLeg7EyeStand'
LEG_CLASS = BASE + 'BP_BeholderPointLeg_Leg7Eye.BP_BeholderPointLeg_Leg7Eye_C'
SHELL_MESH = BASE + 'SM_BeholderBodyStandQuery.SM_BeholderBodyStandQuery'
HEAD_TARGET_TAG = 'Leg7HeadTargetContour'


def _stand_snapshot(leg, expected_world, *, seated):
    import unreal as u

    ed = u.get_editor_subsystem(u.UnrealEditorSubsystem)

    def require_world():
        if (expected_world is None or ed.get_game_world() != expected_world
                or not re.fullmatch(re.escape(BASE) + r'UEDPIE_\d+_' + MAP + r'\.' + MAP,
                                    expected_world.get_path_name())
                or leg is None or leg.get_world() != expected_world
                or leg.get_class().get_path_name() != LEG_CLASS):
            raise ValueError('Expected the Leg7 eye stand in the active PIE world')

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
    if (not isinstance(owner, u.StaticMeshActor) or owner.get_world() != expected_world
            or not owner.actor_has_tag(u.Name('BeholderBodyStandQuery'))
            or owner.get_editor_property('static_mesh_component') != shell):
        raise ValueError('Unexpected query shell owner')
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
        mesh = shell.get_editor_property('static_mesh')
        if (leg.get_editor_property('BodyQueryShell') != shell or shell.get_owner() != owner
                or not mesh or mesh.get_path_name() != SHELL_MESH
                or shell.get_collision_enabled() != u.CollisionEnabled.QUERY_ONLY
                or shell.get_collision_object_type() != u.CollisionChannel.ECC_WORLD_STATIC
                or leg.call_method('HasBodyStandQueryShell', ()) is not True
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
        return (points, lengths, visible, modes,
                tuple(s.get_editor_property('RuntimeDiameter') for s in sections),
                tuple(_transform_signature(c.get_world_transform()) for c in
                      (root, shell, mount, proxy, rim, eye, *cylinders, *sensors)))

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
                             max_preflights, max_joint_bend_degrees):
    """Check routes to the movable, noncolliding target's center and +X axis."""
    import unreal as u

    n, cap, snapshot = _stand_snapshot(leg, expected_world, seated=True)
    initial = snapshot()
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

    def unchanged():
        if (snapshot() != initial or target.get_world() != expected_world
                or _transform_signature(target.get_actor_transform()) != target_signature
                or target.get_editor_property('static_mesh_component') != component
                or component.get_collision_enabled() != u.CollisionEnabled.NO_COLLISION):
            raise RuntimeError('Leg or noncolliding target changed during planning')

    unchanged()
    if not isinstance(lateral_offsets_cm, (tuple, list)) or len(lateral_offsets_cm) > 8:
        raise ValueError('Supply at most eight detour magnitudes')
    offsets = tuple(_number(x, 'head target detour magnitude') for x in lateral_offsets_cm)
    if any(x <= 0. for x in offsets) or any(a >= b for a,b in zip(offsets, offsets[1:])):
        raise ValueError('Detour magnitudes must be positive and increasing')
    if type(max_preflights) is not int or not 1 <= max_preflights <= 33:
        raise ValueError('Invalid preflight budget')
    variants = [(0., 0.)]
    for d in offsets:
        variants.extend(((d, 0.), (-d, 0.), (0., d), (0., -d)))
    attempts, queries = [], 0
    for offset in variants:
        if queries == max_preflights:
            return ExtensionSearchResult('budget_exhausted', None, tuple(attempts))
        try:
            track = propose_head_target_track(point_count=n, max_section_length_cm=cap,
                                              target_center_cm=center, target_forward=direction,
                                              axial_prefix_cm=axial_prefix_cm,
                                              lateral_offset_cm=(0., *offset),
                                              max_joint_bend_degrees=max_joint_bend_degrees)
        except HeadTargetDistanceError:
            return ExtensionSearchResult('distance_unreachable', None, ())
        if track is None:
            attempts.append((offset, None))
            continue
        result = _preflight(leg, track, reverse=True, limit=max_joint_bend_degrees, unchanged=unchanged)
        queries += 1
        attempts.append((offset, result))
        if result == (True, 0, -1):
            return ExtensionSearchResult('selected', track, tuple(attempts))
        if not (result[0] is False and result[1] == 6 and 1 <= result[2] < track.pose_count):
            return ExtensionSearchResult('preflight_unconfirmed', None, tuple(attempts))
    return ExtensionSearchResult('candidates_exhausted', None, tuple(attempts))


def preflight_leg7_return(leg, expected_world, original_track, *, last_verified_pose_index,
                          max_joint_bend_degrees=MODEL_MAX_JOINT_BEND_DEGREES):
    """One read-only check of the traversed path; never step, retry or replan."""
    limit = _number(max_joint_bend_degrees, 'joint bend limit')
    if not 0. <= limit <= MODEL_MAX_JOINT_BEND_DEGREES:
        raise ValueError('Return bend limit must be in [0, 178] degrees')
    _, _, snapshot = _stand_snapshot(leg, expected_world, seated=False)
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
                 max_joint_bend_degrees=MODEL_MAX_JOINT_BEND_DEGREES):
        self._leg = leg
        self._world = expected_world
        self._limit = _number(max_joint_bend_degrees, 'joint bend limit')
        _, _, self._snapshot = _stand_snapshot(leg, expected_world, seated=False)
        self._verified = self._snapshot()
        self._head_target_snapshot = None
        params = dict(axial_prefix_cm=axial_prefix_cm, lateral_offsets_cm=lateral_offsets_cm,
                      max_preflights=max_preflights, max_joint_bend_degrees=self._limit)
        if goal_x_cm is None:
            self._head_target_snapshot = self._read_head_target()
            self._search = search_head_contour_leg7(leg, expected_world, **params)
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

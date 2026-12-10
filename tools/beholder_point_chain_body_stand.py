"""Geometry inputs and stationary scene controls for a separate Leg7 body stand."""

from dataclasses import dataclass
import math

from generate_beholder_body import DIRECTIONS, SIDES
from generate_beholder_housing import APERTURE_RADIUS, OUTER_LIP_X


@dataclass(frozen=True)
class BodyStandGeometry:
    socket_body_local_cm: tuple[float, float, float]
    outward_body_local: tuple[float, float, float]
    eye_world_radius_cm: float
    polygon_aperture_world_radius_cm: float
    controls: tuple[tuple[str, tuple[float, float, float], bool], ...]


def leg7_geometry(*, body_scale, leg_scale, eye_leg_local_radius_cm):
    """Calculate a candidate and points to query, not a clearance verdict.

    Control centers are in BodyShell mesh-local coordinates. Both transforms
    need a separate live readback. The aperture radius is the 144-gon apothem,
    not the distance to the registered collision shapes.
    """
    values = (body_scale, leg_scale, eye_leg_local_radius_cm)
    if any(type(v) not in (float, int) or not math.isfinite(v) or v <= 0 for v in values):
        raise ValueError('Positive finite uniform scales and eye radius required')
    if body_scale != leg_scale:
        raise ValueError('The first body stand requires matching shell and leg scales')
    eye = leg_scale * eye_leg_local_radius_cm
    aperture = body_scale * APERTURE_RADIUS * math.cos(math.pi / SIDES)
    if not 0 < eye < aperture:
        raise ValueError('Eye proxy does not fit the modeled aperture')

    n = DIRECTIONS[7]
    side = (-math.sqrt(.5), math.sqrt(.5), 0.0)
    seat = tuple(OUTER_LIP_X * value for value in n)

    def center(direction, offset):
        return tuple(a + b * offset for a, b in zip(seat, direction, strict=True))

    return BodyStandGeometry(seat, n, eye, aperture, (
        ('axial_approach', center(n, 32.0), False),
        ('socket_center', seat, False),
        ('shell_positive_control', center(side, APERTURE_RADIUS), True),
    ))


def check_stationary_body_shell(leg, body_query_component, *, geometry, shell_transform, guard, own_eye=None):
    """Check exact query shell participation; never apply a pose or ignore an actor.

    The caller must admit the dedicated query component, its identity and exact
    transform, and include those plus the stationary leg and neighbors in ``guard``.
    The stand's standalone TrialSocketRim must be disabled, not used as evidence
    for the shell. Only the explicitly verified own eye may be filtered out.
    """
    import unreal
    from beholder_point_chain_unreal_track import prototype_obstacle_object_types

    if (not isinstance(body_query_component, unreal.StaticMeshComponent)
            or body_query_component.get_world() != leg.get_world()
            or body_query_component.get_collision_enabled() != unreal.CollisionEnabled.QUERY_ONLY
            or body_query_component.get_collision_object_type() != unreal.CollisionChannel.ECC_WORLD_STATIC):
        raise ValueError('Expected the separate live QueryOnly WorldStatic shell')
    rim = leg.get_editor_property('TrialSocketRim')
    if rim.get_collision_enabled() != unreal.CollisionEnabled.NO_COLLISION:
        raise ValueError('Disable the standalone trial rim on the stand instance first')
    if own_eye is not None and (not isinstance(own_eye, unreal.SphereComponent)
            or own_eye.get_owner() != leg or own_eye != leg.get_editor_property('GameplayEyeCollision')
            or own_eye.get_collision_enabled() != unreal.CollisionEnabled.QUERY_ONLY):
        raise ValueError('Expected the live eye component owned by this leg')
    baseline = guard()
    result = []
    for name, local, expect_shell in geometry.controls:
        if guard() != baseline:
            raise RuntimeError('Body stand changed before stationary query')
        center = shell_transform.transform_location(unreal.Vector(*local))
        raw = unreal.SystemLibrary.sphere_overlap_components(
            leg, center, geometry.eye_world_radius_cm, list(prototype_obstacle_object_types()), None, [])
        if raw is None:
            hits = ()
        elif isinstance(raw, unreal.Array):
            hits = tuple(raw)
        elif (isinstance(raw, (tuple, list)) and len(raw) == 2 and type(raw[0]) is bool
              and isinstance(raw[1], (unreal.Array, list, tuple)) and raw[0] == bool(len(raw[1]))):
            hits = tuple(raw[1])
        else:
            raise RuntimeError(f'Ambiguous overlap output in {name}')
        external = hits if own_eye is None else tuple(c for c in hits if c != own_eye)
        if guard() != baseline or external != ((body_query_component,) if expect_shell else ()):
            raise RuntimeError(f'Unexpected stationary query result in {name}: '
                               f'{tuple(c.get_path_name() for c in hits)}')
        result.append((name, tuple(c.get_path_name() for c in hits)))
    return tuple(result)


def preflight_integrated_leg7_seating(world, body):
    """Check the straight route on the assembled body without applying any pose."""
    import unreal as u
    from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz
    from beholder_point_chain_unreal_track import (
        _directed_preflight_output_values, _owned_sections, _read_points, prototype_obstacle_object_types,
    )

    base = '/Game/BeholderPrototype/PointChain/BodyStand/'
    name = 'Lvl_BeholderBodyLeg7Integration'
    editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    if (world is None or editor.get_game_world() != world
            or world.get_path_name() != base + 'UEDPIE_0_' + name + '.' + name
            or body.get_world() != world or not body.actor_has_tag(u.Name('BeholderLeg7Integration'))
            or body.get_class().get_path_name() != base + 'BP_BeholderBody_Leg7Integration.BP_BeholderBody_Leg7Integration_C'):
        raise ValueError('Expected the exact integrated Leg7 body in its own PIE world')

    slot = body.get_editor_property('Leg7')
    leg = slot.get_editor_property('child_actor')
    shell = body.get_editor_property('BodyShell')
    if (leg is None or leg.get_world() != world or slot.get_owner() != body or leg.get_parent_component() != slot
            or leg.get_class().get_path_name() != base + 'BP_BeholderPointLeg_Leg7Eye.BP_BeholderPointLeg_Leg7Eye_C'
            or shell.get_owner() != body
            or shell.get_editor_property('static_mesh').get_path_name() != base + 'SM_BeholderBodyStandQuery.SM_BeholderBodyStandQuery'):
        raise ValueError('Unexpected Leg7 child or shell identity')

    keys = ('LegRoot', 'HeadMount', 'HeadModule', 'GameplayEyeCollision', 'TrialEyeSphere', 'TrialSocketRim')
    root, mount, module, eye, proxy, rim = components = tuple(leg.get_editor_property(k) for k in keys)
    head = module.get_editor_property('child_actor')
    sections = _owned_sections(leg, world)
    if (not head or head.get_world() != world or len(sections) != 10
            or not all(c.get_owner() == leg for c in components)
            or any(s.get_editor_property('RuntimeMaxLength') != 100. or s.get_editor_property('RuntimeDiameter') != 10.
                   for s in sections)):
        raise ValueError('Unexpected integrated head or section inventory')
    cylinders = tuple(s.get_editor_property('Cylinder') for s in sections)
    sensors = tuple(s.get_editor_property('ContactCylinder') for s in sections)
    no_collision = u.CollisionEnabled.NO_COLLISION

    def guard():
        if (editor.get_game_world() != world or leg.get_world() != world
                or body.get_editor_property('Leg7') != slot or slot.get_editor_property('child_actor') != leg
                or body.get_editor_property('BodyShell') != shell or leg.get_editor_property('BodyQueryShell') != shell
                or tuple(leg.get_editor_property(k) for k in keys) != components
                or module.get_editor_property('child_actor') != head or _owned_sections(leg, world) != sections
                or tuple(s.get_editor_property('Cylinder') for s in sections) != cylinders
                or tuple(s.get_editor_property('ContactCylinder') for s in sections) != sensors
                or eye.get_attach_parent() != mount or proxy.get_attach_parent() != mount
                or rim.get_collision_enabled() != no_collision or proxy.get_collision_enabled() != no_collision
                or eye.get_collision_enabled() != u.CollisionEnabled.QUERY_ONLY
                or eye.get_collision_object_type() != u.CollisionChannel.ECC_WORLD_DYNAMIC
                or leg.call_method('HasBodyStandQueryShell', ()) is not True):
            raise RuntimeError('Integrated Leg7 binding or query configuration changed')
        return (_read_points(leg), _transform_signature(body.get_actor_transform()),
                tuple(_transform_signature(c.get_world_transform()) for c in (slot, shell, *components, *cylinders, *sensors)),
                _transform_signature(head.get_actor_transform()),
                tuple(c.get_collision_enabled() for c in (shell, eye, proxy, rim, *cylinders, *sensors)),
                tuple(s.get_editor_property('CurrentLength') for s in sections), tuple(c.is_visible() for c in cylinders))

    poses = tuple(tuple((float(max(0, 100*i - 25*k)), 0., 0.) for i in range(11)) for k in range(41))
    before = guard()
    if before[0] != (True, 11, poses[0]) or before[-2:] != ((100.,) * 10, (True,) * 10):
        raise ValueError('Expected the unchanged straight start pose')
    tf, rt = shell.get_world_transform(), root.get_world_transform()
    geometry = leg7_geometry(body_scale=.25, leg_scale=.25, eye_leg_local_radius_cm=proxy.get_unscaled_sphere_radius())
    seat = tf.transform_location(u.Vector(*geometry.socket_body_local_cm))
    radial = u.MathLibrary.quat_rotate_vector(tf.rotation, u.Vector(*geometry.outward_body_local))
    outward = u.MathLibrary.quat_rotate_vector(rt.rotation, u.Vector(1, 0, 0))
    if (math.dist(_xyz(seat), _xyz(rt.translation)) >= .001 or math.dist(_xyz(radial), _xyz(outward)) >= 1e-6
            or abs(geometry.eye_world_radius_cm - 6.25025) >= .0001
            or abs(eye.get_scaled_sphere_radius() - 6.25) >= .0001
            or math.dist(_xyz(eye.get_world_location()), _xyz(rt.transform_location(u.Vector(*poses[0][-1])))) >= .001):
        raise ValueError('Integrated Leg7 socket or eye geometry does not match the fixture')

    controls = check_stationary_body_shell(leg, shell, geometry=geometry, shell_transform=tf,
                                          guard=guard, own_eye=eye)
    vectors = [u.Vector(*point) for pose in poses for point in pose]
    types = tuple(prototype_obstacle_object_types())
    try:
        raw = leg.call_method('PreflightDirectedSocketRetractionTrack', (vectors, 0, False, list(types), 10.))
    finally:
        if guard() != before:
            raise RuntimeError('Fixture changed during the no-motion route check')
    passed, stage, index = _directed_preflight_output_values(u, raw, vectors, types)
    return dict(passed=passed, failure_stage=stage, unconfirmed_from_index=index, controls=controls,
                candidate_transitions=40, pose_unchanged=True, motion_authorized=False)


def check_straight_body_seating_route(leg, world, body_query_component, *, geometry, shell_transform, guard):
    """Query conservative swept bounds of the straight seating route, without dispatch."""
    from beholder_point_chain_playback import CapsuleEnvelope
    from beholder_point_chain_unreal_clearance import UnrealClearanceBatch
    from beholder_point_chain_unreal_track import (
        _owned_sections, _read_points, prepare_unreal_retraction_track, prototype_obstacle_object_types,
    )

    controls = check_stationary_body_shell(leg, body_query_component, geometry=geometry,
                                           shell_transform=shell_transform, guard=guard)
    baseline = guard()
    start = _read_points(leg)
    sections = _owned_sections(leg, world)
    if (start != (True, 11, tuple((100.0 * i, 0.0, 0.0) for i in range(11))) or len(sections) != 10
            or any(s.get_editor_property('RuntimeDiameter') != 10.0 for s in sections)):
        raise ValueError('Expected the straight extended 11-point, 10 cm diameter fixture')
    _, track = prepare_unreal_retraction_track(
        leg, world, body_center_local_cm=(-OUTER_LIP_X, 0.0, 0.0), mode='normal',
        section_order=tuple(range(10)), shortening_steps=4, max_waypoints=41, max_joint_bend_degrees=10.0)
    if (track.point_count != 11 or track.pose_count != 41 or track.points[:11] != start[2]
            or track.points[-11:] != ((0.0, 0.0, 0.0),) * 11
            or any(not math.isfinite(x) or x < 0 or y != 0 or z != 0 for x, y, z in track.points)):
        raise ValueError('Unexpected route; axial envelope shortcut is not applicable')

    batch = UnrealClearanceBatch(leg, object_types=prototype_obstacle_object_types(), ignored_actors=())

    def query(envelope):
        if guard() != baseline:
            raise RuntimeError('Body stand changed before route query')
        hits = batch._query(envelope)
        if guard() != baseline:
            raise RuntimeError('Body stand changed after route query')
        return hits

    # Exercise the same oriented capsule query path used for route sections,
    # at the rim in the outward axial direction. Do not infer this from a sphere query.
    rim_capsule = CapsuleEnvelope((0., APERTURE_RADIUS, 0.), (24., APERTURE_RADIUS, 0.), 5., 0)
    if query(rim_capsule) != (body_query_component.get_path_name(),):
        raise RuntimeError('Oriented capsule positive control did not identify the query shell')

    eye_radius = geometry.eye_world_radius_cm / batch._scale
    calls = 0
    for edge in range(40):
        a = track.points[edge * 11:(edge + 1) * 11]
        b = track.points[(edge + 1) * 11:(edge + 2) * 11]
        if any(not 0. <= pose[i + 1][0] - pose[i][0] <= 100. for pose in (a, b) for i in range(10)):
            raise ValueError(f'Unexpected section order or dimensions at edge {edge}')
        envelopes = [CapsuleEnvelope(a[-1], b[-1], eye_radius, None)]
        for i in range(10):
            if a[i] == a[i + 1] and b[i] == b[i + 1]:
                continue
            xs = (a[i][0], a[i + 1][0], b[i][0], b[i + 1][0])
            # All linearly interpolated endpoints and cylinder centerlines stay
            # within this one-dimensional interval, expanded by the radius.
            envelopes.append(CapsuleEnvelope((min(xs), 0., 0.), (max(xs), 0., 0.), 5., i))
        for envelope in envelopes:
            calls += 1
            hits = query(envelope)
            if hits:
                return dict(status='envelope_hit', edge=edge, section=envelope.section_index, hits=hits,
                            route_queries=calls, motion_authorized=False)
    return dict(status='no_envelope_hits', transitions=40, route_queries=calls, controls=controls,
                capsule_positive_control=True, motion_authorized=False)


def check_mixed_eye_shell_overlap(leg, world, *, eye, shell, guard):
    """One stationary mixed-hit capsule control on the exact Leg7 eye stand."""
    import unreal as u
    from beholder_point_chain_playback import CapsuleEnvelope
    from beholder_point_chain_unreal_clearance import UnrealClearanceBatch
    from beholder_point_chain_unreal_track import (
        _read_points, _same_object_types_echo, prototype_obstacle_object_types,
    )

    base = '/Game/BeholderPrototype/PointChain/BodyStand/'
    if (world.get_path_name() != base + 'UEDPIE_0_Lvl_BeholderLeg7EyeStand.Lvl_BeholderLeg7EyeStand'
            or u.get_editor_subsystem(u.UnrealEditorSubsystem).get_game_world() != world
            or leg.get_world() != world
            or leg.get_class().get_path_name() != base + 'BP_BeholderPointLeg_Leg7Eye.BP_BeholderPointLeg_Leg7Eye_C'
            or not isinstance(eye, u.SphereComponent) or not isinstance(shell, u.StaticMeshComponent)
            or eye.get_owner() != leg or eye != leg.get_editor_property('GameplayEyeCollision')
            or shell != leg.get_editor_property('BodyQueryShell') or shell.get_world() != world
            or eye.get_collision_enabled() != u.CollisionEnabled.QUERY_ONLY
            or eye.get_collision_object_type() != u.CollisionChannel.ECC_WORLD_DYNAMIC
            or leg.call_method('HasBodyStandQueryShell', ()) is not True):
        raise ValueError('Expected the exact Leg7 eye stand, with its eye and shell query-enabled')

    before = guard()
    start = _read_points(leg)
    if start != (True, 11, tuple((100.0 * i, 0.0, 0.0) for i in range(11))):
        raise ValueError('Mixed hit control requires the unchanged straight start pose')

    def verify():
        if (guard() != before or _read_points(leg) != start
                or leg.get_editor_property('GameplayEyeCollision') != eye
                or leg.get_editor_property('BodyQueryShell') != shell):
            raise RuntimeError('Leg7 fixture changed during mixed-hit control')

    types = tuple(prototype_obstacle_object_types())
    batch = UnrealClearanceBatch(leg, object_types=types, ignored_actors=())
    # Diagnostic capsule spans from the shell rim to the live straight eye;
    # it is deliberately not a route envelope. The Blueprint adds 0.05 world cm.
    a, b = (0., APERTURE_RADIUS, 0.), start[2][-1]
    tf = leg.get_actor_transform()
    verify()
    hits = batch._query(CapsuleEnvelope(a, b, 5.2, None))
    verify()
    if len(hits) != 2 or set(hits) != {eye.get_path_name(), shell.get_path_name()}:
        raise RuntimeError(f'Mixed probe did not identify exactly the eye and shell: {hits!r}')

    raw = leg.call_method('QueryWorldMotionEnvelope', (
        tf.transform_location(u.Vector(*a)), tf.transform_location(u.Vector(*b)), 1.25, list(types),
    ))
    verify()
    if isinstance(raw, (tuple, list)) and len(raw) == 3:
        if not _same_object_types_echo(u, raw[0], types):
            raise RuntimeError('Mixed probe object types echo did not match')
        raw = raw[1:]
    if (not isinstance(raw, (tuple, list)) or len(raw) != 2 or
            type(raw[0]) is not bool or type(raw[1]) is not bool or tuple(raw) != (False, True)):
        raise RuntimeError(f'Mixed Blueprint envelope did not report an issued, blocked query: {raw!r}')
    return dict(hits=hits, clear=False, query_issued=True, pose_unchanged=True, motion_authorized=False)


def prepare_leg7_bent_candidate():
    """Return setup poses and a tip-alignment seating candidate; no Unreal calls."""
    from beholder_point_chain import (
        ChainDimensions, SectionFrame, create_oriented_chain, propose_oriented_chain,
    )
    from beholder_point_chain_blueprint_track import prepare_blueprint_retraction_track

    straight = tuple((100.0 * i, 0.0, 0.0) for i in range(11))
    middle = (*straight[:-1], (998.0, 6.0, 0.0))
    bent = (*straight[:-1], (996.0, 12.0, 0.0))
    model_frame = SectionFrame((1., 0., 0.), (0., 0., 1.))
    start = create_oriented_chain(ChainDimensions(100., (10.,) * 10), straight,
                                  initial_frames=(model_frame,) * 10)
    prepared_bend = propose_oriented_chain(propose_oriented_chain(start, middle), bent)
    plan, track = prepare_blueprint_retraction_track(
        prepared_bend, body_center=(-OUTER_LIP_X, 0., 0.), mode='normal', section_order=tuple(range(10)),
        alignment='tip_only', max_joint_bend_degrees=10., max_alignment_step_degrees=5.,
        shortening_steps=4, max_waypoints=43,
    )
    phases = tuple(step.phase for step in plan.steps)
    if (track.point_count != 11 or track.pose_count != 43 or track.points[:11] != bent
            or track.points[-11:] != ((0., 0., 0.),) * 11
            or phases != ('start', 'align', 'align') + ('shorten',) * 39 + ('seated',)):
        raise ValueError('Unexpected Leg7 bent seating candidate')
    return (straight, middle, bent), track


def prepare_leg7_s_candidate(*, max_joint_bend_degrees):
    """Build a diagnostic S track in LegRoot coordinates, without Unreal calls.

    Stored from extended to seated; reverse traversal feeds the points along
    the guide. This is not the normal sequential retraction planner: chords
    straddling a guide vertex can change length while sliding along the guide.
    """
    from beholder_point_chain_blueprint_track import (
        BlueprintRetractionTrack, MAX_CANDIDATE_POINTS, require_track_bend_limit,
    )

    headings = (0., 0., 0., 7., 14., 14., 7., 0., -7., -14.)
    ticks_per_span = 4
    span = 99.0  # Local cm of guide arc, below the 100 cm section limit.
    n = len(headings) + 1
    total_ticks = ticks_per_span * len(headings)
    deltas = tuple((span * math.cos(math.radians(a)), span * math.sin(math.radians(a)))
                   for a in headings)
    vertices = [(0., 0.)]
    for dx, dy in deltas:
        x, y = vertices[-1]
        vertices.append((x + dx, y + dy))

    def sample(tick):
        index, remainder = divmod(tick, ticks_per_span)
        x, y = vertices[index]
        if remainder:
            dx, dy = deltas[index]
            fraction = remainder / ticks_per_span
            x, y = x + dx * fraction, y + dy * fraction
        return x, y, 0.

    points = tuple(sample(max(0, ticks_per_span * i - k))
                   for k in range(total_ticks + 1) for i in range(n))
    if len(points) > MAX_CANDIDATE_POINTS:
        raise ValueError('S candidate exceeds the directed preflight point budget')
    for start in range(0, len(points), n):
        pose = points[start:start + n]
        if any(math.dist(a, b) > 100. for a, b in zip(pose, pose[1:])):
            raise ValueError(f'S candidate exceeds section length at pose {start // n}')
    track = BlueprintRetractionTrack(points, n, total_ticks + 1)
    require_track_bend_limit(track, max_joint_bend_degrees)
    return track


def prepare_leg7_point_count_candidate(point_count):
    """Build a bounded straight reference track for a non-default Leg7 instance."""
    from beholder_point_chain import ChainDimensions, SectionFrame, create_oriented_chain
    from beholder_point_chain_blueprint_track import prepare_blueprint_retraction_track

    if type(point_count) is not int or point_count not in (2, 6):
        raise ValueError('This diagnostic admits only the minimum and six-point fixtures')
    sections = point_count - 1
    straight = tuple((100. * i, 0., 0.) for i in range(point_count))
    frame = SectionFrame((1., 0., 0.), (0., 0., 1.))
    start = create_oriented_chain(ChainDimensions(100., (10.,) * sections, point_count=point_count),
                                  straight, initial_frames=(frame,) * sections)
    pose_count = 1 + 4 * sections
    _, track = prepare_blueprint_retraction_track(
        start, body_center=(-OUTER_LIP_X, 0., 0.), mode='normal', section_order=tuple(range(sections)),
        max_joint_bend_degrees=10., shortening_steps=4, max_waypoints=pose_count,
    )
    expected = tuple((float(max(0, 100*i - 25*k)), 0., 0.)
                     for k in range(pose_count) for i in range(point_count))
    if (track.point_count != point_count or track.pose_count != pose_count
            or tuple(track.points) != expected):
        raise ValueError('Unexpected non-default Leg7 straight reference track')
    return track


def verify_leg7_point_count_cycle(leg, world, *, point_count, guard):
    """Run one guarded cycle on an already-created diagnostic instance; never spawn or retry."""
    import unreal as u
    from beholder_point_chain_contact_sensor_probe import _transform_signature, _xyz
    from beholder_point_chain_unreal_track import (
        _directed_preflight_output_values, _owned_sections, _read_points, _step_output_values,
        prototype_obstacle_object_types,
    )

    track = prepare_leg7_point_count_candidate(point_count)
    editor = u.get_editor_subsystem(u.UnrealEditorSubsystem)
    base = '/Game/BeholderPrototype/PointChain/BodyStand/'
    if (editor.get_game_world() != world or leg.get_world() != world
            or leg.get_class().get_path_name() != base + 'BP_BeholderPointLeg_Leg7Eye.BP_BeholderPointLeg_Leg7Eye_C'):
        raise ValueError('Expected a live Leg7 eye fixture in the explicitly admitted PIE world')
    unchanged = guard()
    sections = _owned_sections(leg, world)
    if len(sections) != point_count - 1:
        raise ValueError('Unexpected number of owned sections')
    root, mount, eye = (leg.get_editor_property(k) for k in ('LegRoot', 'HeadMount', 'GameplayEyeCollision'))
    cylinders = tuple(s.get_editor_property('Cylinder') for s in sections)
    sensors = tuple(s.get_editor_property('ContactCylinder') for s in sections)
    types = tuple(prototype_obstacle_object_types())
    vectors = [u.Vector(*p) for p in track.points]
    end = track.pose_count - 1

    def require(condition, message):
        if not condition:
            raise RuntimeError(message)

    def read(cursor):
        require(guard() == unchanged and editor.get_game_world() == world and leg.get_world() == world
                and _owned_sections(leg, world) == sections and leg.call_method('HasBodyStandQueryShell', ()) is True,
                f'Fixture changed at pose {cursor}')
        pose = track.points[cursor * point_count:(cursor + 1) * point_count]
        require(_read_points(leg) == (True, point_count, pose), f'Wrong points at pose {cursor}')
        lengths = tuple(b[0] - a[0] for a, b in zip(pose, pose[1:]))
        require(tuple(s.get_editor_property('CurrentLength') for s in sections) == lengths
                and tuple(c.is_visible() for c in cylinders) == tuple(n > 0. for n in lengths),
                f'Wrong section lengths or visibility at pose {cursor}')
        tip = root.get_world_transform().transform_location(u.Vector(*pose[-1]))
        require(eye.get_attach_parent() == mount and eye.get_collision_enabled() == u.CollisionEnabled.QUERY_ONLY
                and all(math.dist(_xyz(c.get_world_location()), _xyz(tip)) < .001 for c in (eye, mount)),
                f'Eye or head does not follow the last point at pose {cursor}')
        return (tuple(_transform_signature(c.get_world_transform()) for c in (*cylinders, mount, eye)),
                tuple(c.get_collision_enabled() for c in sensors))

    initial = read(0)
    for cursor, reverse, stop in ((0, False, end), (end, True, 0)):
        before = read(cursor)
        raw = leg.call_method('PreflightDirectedSocketRetractionTrack', (vectors, cursor, reverse, list(types), 10.))
        result = _directed_preflight_output_values(u, raw, vectors, types)
        require(result == (True, 0, -1) and read(cursor) == before, f'Cycle preflight failed: {cursor}, {result}')
        direction = -1 if reverse else 1
        for index in range(cursor, stop, direction):
            raw = leg.call_method('StepBendCheckedSocketRetractionTrack', (vectors, index, reverse, list(types), 10.))
            result = _step_output_values(u, raw, vectors, types)
            require(result == (True, index + direction), f'Cycle step failed: {index}, {reverse}, {result}')
            read(index + direction)
        if not reverse:
            require(read(end)[1] == (u.CollisionEnabled.NO_COLLISION,) * (point_count - 1),
                    'A zero-length section still has an enabled sensor')

    final = read(0)
    require(final[1] == initial[1], 'Initial sensor modes were not restored')
    for (p, q, s), (p2, q2, s2) in zip(initial[0], final[0], strict=True):
        require(math.dist(p, p2) < .001 and min(math.dist(q, q2), math.dist(q, tuple(-x for x in q2))) < 1e-7
                and math.dist(s, s2) < 1e-7, 'Initial component transform was not restored')
    return dict(point_count=point_count, sections=point_count - 1, forward=end, reverse=end, restored=True)

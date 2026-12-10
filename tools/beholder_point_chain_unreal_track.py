"""Editor-Python adapters for explicit point-chain planning, selection and steps.

No automatic execution, actor lookup, setup, Tick, or asset edits. The caller
owns the explicit PIE world/actor selection and the tested collision filter.
"""

from dataclasses import dataclass
import math
import reprlib

from beholder_point_chain import (
    ChainDimensions, SectionFrame, _dot, _number, _vector, create_oriented_chain,
)
from beholder_point_chain_blueprint_track import (
    BlueprintRetractionTrack,
    MAX_CANDIDATE_POINT_COUNT,
    MAX_CANDIDATE_POINTS,
    MAX_CANDIDATE_POSES,
    MAX_TRACK_POINTS,
    advance_checked_track_edge,
    prepare_blueprint_retraction_candidates,
    prepare_blueprint_retraction_track,
)
from beholder_point_chain_unreal_clearance import UnrealClearanceBatch, _xyz


_LEG_CLASS = (
    "/Game/BeholderPrototype/PointChain/BP_BeholderPointLeg.BP_BeholderPointLeg_C"
)
_SECTION_CLASS = (
    "/Game/BeholderPrototype/PointChain/BP_BeholderSection.BP_BeholderSection_C"
)
_UNREAL_FRAME_READBACK_LIMIT = 1e-6


def _require_leg_world(unreal, editor, leg, expected_world):
    if (expected_world is None or editor.get_game_world() != expected_world
            or not isinstance(leg, unreal.Actor) or leg.get_world() != expected_world
            or leg.get_class().get_path_name() != _LEG_CLASS):
        raise ValueError("Expected an explicit instance of BP_BeholderPointLeg in the current PIE world")


def _owned_sections(leg, expected_world):
    sections = tuple(leg.get_editor_property("Sections"))
    if any(s is None or s.get_owner() != leg or s.get_world() != expected_world
           or s.get_class().get_path_name() != _SECTION_CLASS for s in sections):
        raise ValueError("Unexpected section class or ownership")
    return sections


def _read_points(leg):
    ready, count, points = leg.call_method("GetSocketRetractionPoints", ())
    return ready, count, tuple(_xyz(p) for p in points)


def _section_frame_from_readback(index, axis, transverse):
    """Remove only bounded Unreal readback drift, preserving the roll direction."""
    axis = _vector(axis, "section longitudinal readback")
    transverse = _vector(transverse, "section transverse readback")
    axis_norm = math.hypot(*axis)
    transverse_norm = math.hypot(*transverse)
    limit = _UNREAL_FRAME_READBACK_LIMIT
    if max(abs(axis_norm - 1.0), abs(transverse_norm - 1.0)) > limit:
        raise ValueError(
            f"Section {index}: frame readback length outside tolerance: "
            f"norms=({axis_norm:.17g}, {transverse_norm:.17g})"
        )
    dot = _dot(axis, transverse)
    if abs(dot) > limit:
        raise ValueError(
            f"Section {index}: frame readback not perpendicular within tolerance (dot={dot:.17g})"
        )
    unit_axis = tuple(v / axis_norm for v in axis)
    projection = _dot(unit_axis, transverse)
    tangent = tuple(v - projection * u for v, u in zip(transverse, unit_axis))
    tangent_norm = math.hypot(*tangent)
    unit_transverse = tuple(v / tangent_norm for v in tangent)
    return SectionFrame(unit_axis, unit_transverse)


def _capture_retraction_start(leg, expected_world, body_center_local_cm):
    import unreal

    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)
    _require_leg_world(unreal, editor, leg, expected_world)
    body = _vector(body_center_local_cm, "leg-local body center")
    if not (body[0] < 0 and body[1:] == (0.0, 0.0)):
        raise ValueError("Prototype mounting requires the body center directly behind the socket on -X")

    def capture():
        _require_leg_world(unreal, editor, leg, expected_world)
        ready, count, points = _read_points(leg)
        sections = _owned_sections(leg, expected_world)
        if (ready is not True or type(count) is not int or count < 2
                or len(points) != count or len(sections) != count - 1):
            raise ValueError("The live leg has not published a complete ready chain")
        data = []
        for section in sections:
            end, rotation = section.call_method("GetEndMount", ())
            # Blueprint cylinder +Z is longitudinal; Python SectionFrame uses
            # +X longitudinal. Map UE +X to the candidate transverse axis.
            data.append((_xyz(end), _xyz(unreal.MathLibrary.get_up_vector(rotation)),
                         _xyz(unreal.MathLibrary.get_forward_vector(rotation)),
                         section.get_editor_property("RuntimeMaxLength"),
                         section.get_editor_property("RuntimeDiameter")))
        return count, points, sections, tuple(data)

    captured = capture()
    count, points, sections, data = captured
    maximum = data[0][3]
    frames = []
    for i, (end, axis, transverse, section_max, _) in enumerate(data):
        if end != points[i + 1] or section_max != maximum:
            raise ValueError("Section endpoints or maximum length disagree with the published chain")
        delta = tuple(b - a for a, b in zip(points[i], points[i + 1]))
        length = math.hypot(*delta)
        frame = _section_frame_from_readback(i, axis, transverse)
        if length > 0:
            mismatch = math.dist(frame.axis, tuple(d / length for d in delta))
            if mismatch > _UNREAL_FRAME_READBACK_LIMIT:
                raise ValueError(f"Section {i}: axis disagrees with its endpoints (residual {mismatch:.17g})")
        frames.append(frame)
    dimensions = ChainDimensions(maximum, tuple(row[4] for row in data), point_count=count)
    start = create_oriented_chain(dimensions, points, initial_frames=tuple(frames))

    def check_snapshot():
        if capture() != captured:
            raise RuntimeError("The published leg state changed while preparing the track")

    return body, start, sections, check_snapshot


def prepare_unreal_retraction_track(leg, expected_world, *, body_center_local_cm,
                                    mode, section_order=None, preflight_object_types=None,
                                    **planner_options):
    """Plan for the prototype socket at LegRoot origin, outward +X.

    Return (RetractionPlan, BlueprintRetractionTrack) without applying it.
    Supply preflight_object_types to opt into scene queries; the body center
    is always supplied in leg-local coordinates.
    """
    body, start, sections, check_snapshot = _capture_retraction_start(
        leg, expected_world, body_center_local_cm,
    )
    check_geometry = None
    if preflight_object_types is not None:
        if "preflight" in planner_options or "eye_radius_cm" in planner_options:
            raise ValueError("Live preflight derives its callback and eye radius from the leg")
        batch, geometry, check_geometry = _clearance_context(
            leg, expected_world, preflight_object_types,
        )
        if geometry[:2] != (sections, start.layout.dimensions.diameters_cm):
            raise RuntimeError("Section geometry changed before clearance preflight")

        def preflight(envelope):
            check_geometry()
            verdict = batch.preflight_clearance(envelope)
            check_geometry()
            return verdict

        planner_options.update(preflight=preflight, eye_radius_cm=geometry[2])
    prepared = prepare_blueprint_retraction_track(
        start, body_center=body, mode=mode, section_order=section_order, **planner_options,
    )
    if check_geometry is not None:
        check_geometry()
    check_snapshot()
    return prepared


def prepare_unreal_retraction_candidates(leg, expected_world, *, body_center_local_cm,
                                        mode, max_joint_bend_degrees, shortening_steps,
                                        section_order=None, max_alignment_step_degrees=10.0):
    """Return primary/alternate (plan, track) pairs from one live snapshot.

    For SelectSocketRetractionTrackCandidate, use each track's points as
    FVector arrays, pose indices 0, and Reverse=false. This function neither
    calls the selector nor queries obstacles, starts PIE, or applies a pose.
    """
    body, start, _, check_snapshot = _capture_retraction_start(
        leg, expected_world, body_center_local_cm,
    )
    candidates = prepare_blueprint_retraction_candidates(
        start, body_center=body, mode=mode, section_order=section_order,
        max_joint_bend_degrees=max_joint_bend_degrees,
        max_alignment_step_degrees=max_alignment_step_degrees, shortening_steps=shortening_steps,
    )
    check_snapshot()
    return candidates


@dataclass(frozen=True)
class UnrealRetractionCandidateSelection:
    selected_track: BlueprintRetractionTrack | None
    selected_candidate: int
    primary_failure_stage: int
    primary_from_index: int
    alternate_failure_stage: int
    alternate_from_index: int


def _selector_output_diagnostic(result):
    """Describe an unexpected binding result without coercing or accepting it."""
    def type_name(value):
        cls = type(value)
        return f"{cls.__module__}.{cls.__qualname__}"

    details = [f"type={type_name(result)}", f"value={reprlib.repr(result)}"]
    if isinstance(result, (tuple, list)):
        details.append(f"length={len(result)}")
        details.append(f"item_types={[type_name(value) for value in result[:8]]}")
    return "; ".join(details)


def _same_vector_echo(unreal, echo, sent):
    return (isinstance(echo, unreal.Array) and len(echo) == len(sent)
            and all(isinstance(actual, unreal.Vector) and _xyz(actual) == _xyz(expected)
                    for actual, expected in zip(echo, sent)))


def _same_object_types_echo(unreal, echo, sent):
    return (isinstance(echo, unreal.Array) and len(echo) == len(sent)
            and all(isinstance(actual, unreal.ObjectTypeQuery) and actual == expected
                    for actual, expected in zip(echo, sent)))


def _selector_output_values(unreal, result, primary_vectors, alternate_vectors, object_types):
    """Strip UE 5.6 in/out array echoes only when they match the dispatched inputs."""
    values = result
    if isinstance(result, (tuple, list)) and len(result) == 8:
        primary_echo, alternate_echo, types_echo = result[:3]

        if (not _same_vector_echo(unreal, primary_echo, primary_vectors)
                or not _same_vector_echo(unreal, alternate_echo, alternate_vectors)
                or not _same_object_types_echo(unreal, types_echo, object_types)):
            raise RuntimeError(
                "Blueprint candidate selector array echoes do not match the inputs: "
                + _selector_output_diagnostic(result)
            )
        values = result[3:]
    if not isinstance(values, (tuple, list)) or len(values) != 5 or any(type(v) is not int for v in values):
        raise RuntimeError(
            "Unexpected Blueprint candidate selector output (expected five integers with optional UE array echoes): "
            + _selector_output_diagnostic(result)
        )
    return values


def select_unreal_retraction_candidate(leg, expected_world, primary_track, alternate_track, *,
                                      object_types, max_joint_bend_degrees):
    """Explicitly preflight two freshly prepared retraction tracks in Blueprint.

    Both tracks must start at pose zero of the current leg. The selector alone
    decides whether to query the alternate. This adapter does not apply a pose,
    start PIE, schedule movement, or clear the route for later execution.
    """
    import unreal

    limit = _number(max_joint_bend_degrees, "maximum joint bend")
    if not 0.0 <= limit <= 180.0:
        raise ValueError("Maximum joint bend must be in [0, 180] degrees")
    types = tuple(object_types)
    _, _, check_geometry = _clearance_context(leg, expected_world, types)
    snapshot = _read_points(leg)
    ready, count, points = snapshot
    if (ready is not True or type(count) is not int or len(points) != count
            or not 2 <= count <= MAX_CANDIDATE_POINT_COUNT):
        raise ValueError("The live leg has not published a ready candidate chain")

    def as_vectors(track):
        if (type(track) is not BlueprintRetractionTrack or track.point_count != count
                or type(track.pose_count) is not int or not 2 <= track.pose_count <= MAX_CANDIDATE_POSES
                or len(track.points) != count * track.pose_count
                or len(track.points) > MAX_CANDIDATE_POINTS):
            raise ValueError("Candidate does not fit the directed Blueprint preflight budget")
        coords = tuple(_vector(p, "candidate point") for p in track.points)
        if coords[:count] != points:
            raise ValueError("Candidate starts at a different pose than the live leg")
        return [unreal.Vector(*p) for p in coords]

    tracks = primary_track, alternate_track
    primary_vectors, alternate_vectors = (as_vectors(track) for track in tracks)
    check_geometry()
    if _read_points(leg) != snapshot:
        raise RuntimeError("The published leg state changed before candidate selection")
    result = leg.call_method("SelectSocketRetractionTrackCandidate", (
        primary_vectors, 0, alternate_vectors, 0, False, list(types), limit,
    ))
    check_geometry()
    if _read_points(leg) != snapshot:
        raise RuntimeError("The published leg state changed during candidate selection")

    values = _selector_output_values(unreal, result, primary_vectors, alternate_vectors, types)
    selected, primary_stage, primary_index, alternate_stage, alternate_index = values
    expected = -1
    if primary_stage == 0:
        expected = 0
    elif primary_stage == 6 and alternate_stage == 0:
        expected = 1
    if (selected != expected or primary_stage not in range(7)
            or (primary_stage != 6 and (alternate_stage, alternate_index) != (-1, -1))
            or (primary_stage == 6 and alternate_stage not in range(7))
            or not -1 <= primary_index < primary_track.pose_count
            or not -1 <= alternate_index < alternate_track.pose_count
            or (primary_stage == 0 and primary_index != -1)
            or (alternate_stage == 0 and alternate_index != -1)):
        raise RuntimeError(
            "Inconsistent Blueprint candidate selector output: " + _selector_output_diagnostic(result)
        )
    return UnrealRetractionCandidateSelection(tracks[selected] if selected >= 0 else None, *values)


def prototype_obstacle_object_types(*, extra=()):
    """Baseline WorldStatic/WorldDynamic for the stock UE object query mapping.

    Add any other blocking object types used by the scene. This helper does not
    verify channel mappings or scene coverage and does not issue a query.
    """
    import unreal

    query = unreal.ObjectTypeQuery
    types = (query.OBJECT_TYPE_QUERY1, query.OBJECT_TYPE_QUERY2, *extra)
    if any(not isinstance(value, query) for value in types):
        raise ValueError("Additional blockers must be Unreal object query types")
    return tuple(dict.fromkeys(types))


def _clearance_context(leg, expected_world, object_types):
    """Share the live query configuration between planning and execution."""
    import unreal

    editor = unreal.get_editor_subsystem(unreal.UnrealEditorSubsystem)

    def require_world():
        _require_leg_world(unreal, editor, leg, expected_world)

    require_world()
    root = leg.get_editor_property("LegRoot")
    mount = leg.get_editor_property("HeadMount")
    sphere = leg.get_editor_property("TrialEyeSphere")
    rim = leg.get_editor_property("TrialSocketRim")
    if (not isinstance(sphere, unreal.SphereComponent)
            or not isinstance(rim, unreal.StaticMeshComponent)
            or any(c is None or c.get_owner() != leg for c in (root, mount, sphere, rim))
            or leg.get_editor_property("root_component") != root
            or rim.get_attach_parent() != root or mount.get_attach_parent() != root
            or sphere.get_attach_parent() != mount
            or _xyz(sphere.get_editor_property("relative_location")) != (0.0, 0.0, 0.0)
            or any(_xyz(c.get_editor_property("relative_scale3d")) != (1.0, 1.0, 1.0)
                   for c in (mount, sphere))):
        raise ValueError("Unexpected eye/socket component ownership or frame")

    object_types = tuple(object_types)
    if not all(value in object_types for value in prototype_obstacle_object_types()):
        raise ValueError("Prototype filter must include WorldStatic and WorldDynamic")
    batch = UnrealClearanceBatch(leg, object_types=object_types, ignored_actors=())
    query_modes = (unreal.CollisionEnabled.QUERY_ONLY, unreal.CollisionEnabled.QUERY_AND_PHYSICS)

    def geometry_signature():
        require_world()
        if not batch._same_frame():
            raise RuntimeError("Leg frame changed; stop without retrying")
        if (any(c.get_owner() != leg for c in (root, mount, sphere, rim))
                or leg.get_editor_property("root_component") != root
                or rim.get_attach_parent() != root or mount.get_attach_parent() != root
                or sphere.get_attach_parent() != mount
                or _xyz(sphere.get_editor_property("relative_location")) != (0.0, 0.0, 0.0)
                or any(_xyz(c.get_editor_property("relative_scale3d")) != (1.0, 1.0, 1.0)
                       for c in (mount, sphere))):
            raise RuntimeError("Eye/socket component frame changed")
        rim_mode = rim.get_collision_enabled()
        if (rim_mode not in query_modes
                or rim.get_collision_object_type() != unreal.CollisionChannel.ECC_WORLD_STATIC):
            raise RuntimeError("Socket rim must be query-enabled WorldStatic; no movement offered")
        # Eye motion is checked by the swept query envelope. Its own component
        # must not mask a blocker by colliding with that same envelope.
        if sphere.get_collision_enabled() != unreal.CollisionEnabled.NO_COLLISION:
            raise RuntimeError("This adapter requires the eye query proxy to be disabled")
        sections = _owned_sections(leg, expected_world)
        mesh = rim.get_editor_property("static_mesh")
        if mesh is None:
            raise ValueError("Socket rim must have a mesh")
        rotation = rim.get_editor_property("relative_rotation")
        return (sections, tuple(s.get_editor_property("RuntimeDiameter") for s in sections),
                sphere.get_unscaled_sphere_radius(), mesh, rim_mode,
                _xyz(rim.get_editor_property("relative_location")),
                _xyz(rim.get_editor_property("relative_scale3d")),
                (rotation.pitch, rotation.yaw, rotation.roll))

    geometry = geometry_signature()

    def check_geometry():
        if geometry_signature() != geometry:
            raise RuntimeError("Leg geometry changed; stop without retrying")

    return batch, geometry, check_geometry


def advance_one_unreal_track_edge(leg, expected_world, track, pose_index, *, object_types,
                                  max_joint_bend_degrees):
    """Return (step result, last clearance diagnostic), or raise and stop.

    object_types must cover the query-enabled rim and other intended blockers.
    No actors are ignored. Do not exclude the leg itself: it owns the rim.
    This is not a packaged-game controller or a proof of filter coverage.
    """
    import unreal

    batch, geometry, check_geometry = _clearance_context(leg, expected_world, object_types)

    def read_points():
        check_geometry()
        return _read_points(leg)

    def advance(points, index):
        check_geometry()
        vectors = [unreal.Vector(*p) for p in points]
        return leg.call_method("AdvanceSocketRetractionTrack", (vectors, index))

    result = advance_checked_track_edge(
        track, pose_index, section_diameters_cm=geometry[1], eye_radius_cm=geometry[2],
        max_joint_bend_degrees=max_joint_bend_degrees,
        read_points=read_points, is_clear=batch.is_clear, advance=advance,
    )
    return result, batch.last_result


def diagnose_unreal_socket_transition(leg, expected_world, start_points, end_points, *, object_types):
    """Return Blueprint (Status, PartIndex) for one transition, without moving.

    Use only for an explicitly identified live leg in an existing PIE world.
    PartIndex identifies a section (>=0), the eye (-1), or no part (-2).
    The result does not identify the obstacle that overlapped.
    """
    import unreal

    start = tuple(_vector(p, "transition start point") for p in start_points)
    end = tuple(_vector(p, "transition end point") for p in end_points)
    n = len(start)
    if not 2 <= n <= MAX_CANDIDATE_POINT_COUNT or len(end) != n:
        raise ValueError("Expected two poses with the same admitted point count")
    types = tuple(object_types)
    starts = [unreal.Vector(*p) for p in start]
    ends = [unreal.Vector(*p) for p in end]
    _, _, check_geometry = _clearance_context(leg, expected_world, types)
    check_geometry()
    snapshot = _read_points(leg)
    if snapshot != (True, n, start):
        raise ValueError("Published leg points do not match the diagnostic transition start")

    raw = leg.call_method("CheckSocketTransitionClearanceStatus", (starts, ends, list(types)))
    check_geometry()
    if _read_points(leg) != snapshot:
        raise RuntimeError("Published points changed during the transition diagnostic")

    return _transition_clearance_output_values(unreal, raw, starts, ends, types)


def _transition_clearance_output_values(unreal, raw, starts, ends, types):
    n = len(starts)
    values = raw
    if isinstance(raw, (tuple, list)) and len(raw) == 5:
        if (not _same_vector_echo(unreal, raw[0], starts)
                or not _same_vector_echo(unreal, raw[1], ends)
                or not _same_object_types_echo(unreal, raw[2], types)):
            raise RuntimeError("Transition diagnostic array echoes do not match the inputs: "
                               + _selector_output_diagnostic(raw))
        values = raw[3:]
    if (not isinstance(values, (tuple, list)) or len(values) != 2
            or any(type(v) is not int for v in values)):
        raise RuntimeError("Unexpected transition diagnostic output: " + _selector_output_diagnostic(raw))
    status, part = values
    if (status not in (0, 1, 2) or not -2 <= part < n - 1
            or (status == 1 and part != -2) or (status == 2 and part == -2)):
        raise RuntimeError("Inconsistent transition diagnostic output: " + _selector_output_diagnostic(raw))
    return status, part


def _directed_track_inputs(track, pose_index, reverse, max_joint_bend_degrees):
    if type(reverse) is not bool or type(pose_index) is not int:
        raise ValueError("An explicit boolean direction and integer pose index are required")
    limit = _number(max_joint_bend_degrees, "maximum joint bend")
    if not 0.0 <= limit <= 180.0:
        raise ValueError("Maximum joint bend must be in [0, 180] degrees")
    if (type(track) is not BlueprintRetractionTrack or type(track.point_count) is not int
            or not 2 <= track.point_count <= MAX_CANDIDATE_POINT_COUNT
            or type(track.pose_count) is not int or not 0 <= pose_index < track.pose_count
            or len(track.points) != track.point_count * track.pose_count
            or len(track.points) > MAX_TRACK_POINTS):
        raise ValueError("Track shape or cursor is outside the Blueprint limits")
    return limit, tuple(_vector(p, "track point") for p in track.points)


@dataclass(frozen=True)
class UnrealDirectedRetractionPreflight:
    status: str  # passed, rejected, or at_end (no query).
    failure_stage: int | None
    unconfirmed_from_index: int


def _directed_preflight_output_values(unreal, result, vectors, object_types):
    """Decode the status triple and check optional UE in/out array echoes."""
    values = result
    if isinstance(result, (tuple, list)) and len(result) == 5:
        if (not _same_vector_echo(unreal, result[0], vectors)
                or not _same_object_types_echo(unreal, result[1], object_types)):
            raise RuntimeError("Blueprint directed preflight array echoes do not match the inputs: "
                               + _selector_output_diagnostic(result))
        values = result[2:]
    if (not isinstance(values, (tuple, list)) or len(values) != 3 or type(values[0]) is not bool
            or type(values[1]) is not int or type(values[2]) is not int):
        raise RuntimeError("Unexpected Blueprint directed preflight output: "
                           + _selector_output_diagnostic(result))
    return values[0], values[1], values[2]


def preflight_unreal_blueprint_retraction_track(leg, expected_world, track, pose_index, *,
                                                reverse, object_types, max_joint_bend_degrees):
    """Check the remaining track in the chosen direction without stepping."""
    import unreal

    limit, coords = _directed_track_inputs(track, pose_index, reverse, max_joint_bend_degrees)
    n = track.point_count
    offset = pose_index * n
    snapshot = True, n, coords[offset:offset + n]
    types = tuple(object_types)
    _, _, check_geometry = _clearance_context(leg, expected_world, types)
    check_geometry()
    if _read_points(leg) != snapshot:
        raise ValueError("Published leg points do not match the track cursor")

    remaining = pose_index + 1 if reverse else track.pose_count - pose_index
    if remaining == 1:
        return UnrealDirectedRetractionPreflight("at_end", None, -1)
    if remaining > MAX_CANDIDATE_POSES or remaining * n > MAX_CANDIDATE_POINTS:
        return UnrealDirectedRetractionPreflight("rejected", 1, -1)

    vectors = [unreal.Vector(*p) for p in coords]
    check_geometry()
    if _read_points(leg) != snapshot:
        raise RuntimeError("The published leg pose changed before preflight")
    result = leg.call_method("PreflightDirectedSocketRetractionTrack", (
        vectors, pose_index, reverse, list(types), limit,
    ))
    check_geometry()
    if _read_points(leg) != snapshot:
        raise RuntimeError("The published leg pose changed during preflight")
    passed, stage, index = _directed_preflight_output_values(unreal, result, vectors, types)
    low, high = (0, pose_index) if reverse else (pose_index, track.pose_count - 1)
    if (stage not in range(7) or passed != (stage == 0)
            or (index != -1 and (stage in (0, 1, 2) or not low <= index <= high))
            or (stage in (5, 6) and index == -1)
            or (stage in (3, 4, 6) and index == (low if reverse else high))):
        raise RuntimeError("Inconsistent Blueprint directed preflight output")
    return UnrealDirectedRetractionPreflight("passed" if passed else "rejected", stage, index)


def _step_output_values(unreal, result, vectors, object_types):
    """Read the status pair, checking the optional in/out array prefix first."""
    values = result
    if isinstance(result, (tuple, list)) and len(result) == 4:
        if (not _same_vector_echo(unreal, result[0], vectors)
                or not _same_object_types_echo(unreal, result[1], object_types)):
            raise RuntimeError(
                "Blueprint step array echoes do not match the inputs; inspect the live pose before retrying: "
                + _selector_output_diagnostic(result)
            )
        values = result[2:]
    if (not isinstance(values, (tuple, list)) or len(values) != 2
            or type(values[0]) is not bool or type(values[1]) is not int):
        raise RuntimeError(
            "Unexpected Blueprint step output; inspect the live pose before retrying: "
            + _selector_output_diagnostic(result)
        )
    return values[0], values[1]


def step_unreal_blueprint_retraction_track(leg, expected_world, track, pose_index, *, reverse,
                                           object_types, max_joint_bend_degrees):
    """Explicitly dispatch at most one directed Blueprint step in an existing PIE world.

    Return (accepted, next_pose_index). Blueprint checks bend and clearance;
    Python only validates the handoff and reads back the published pose. If
    dispatch or readback raises, inspect the live pose before trying again.
    This function does not retry, roll back, or schedule further steps.
    """
    import unreal

    limit, coords = _directed_track_inputs(track, pose_index, reverse, max_joint_bend_degrees)
    n = track.point_count

    def pose_at(index):
        offset = index * n
        return coords[offset:offset + n]

    types = tuple(object_types)
    _, _, check_geometry = _clearance_context(leg, expected_world, types)
    start = pose_at(pose_index)
    check_geometry()
    if _read_points(leg) != (True, n, start):
        raise ValueError("Published leg points do not match the track cursor")
    target_index = pose_index + (-1 if reverse else 1)
    if not 0 <= target_index < track.pose_count:
        return False, pose_index

    vectors = [unreal.Vector(*p) for p in coords]
    check_geometry()
    if _read_points(leg) != (True, n, start):
        raise RuntimeError("The published leg pose changed before step dispatch")
    result = leg.call_method("StepBendCheckedSocketRetractionTrack", (
        vectors, pose_index, reverse, list(types), limit,
    ))
    check_geometry()
    accepted, next_index = _step_output_values(unreal, result, vectors, types)
    expected_index = target_index if accepted else pose_index
    if next_index != expected_index or _read_points(leg) != (True, n, pose_at(expected_index)):
        raise RuntimeError("Blueprint step and pose readback disagree; inspect the live pose before retrying")
    return accepted, next_index

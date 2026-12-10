"""Pack a path and coordinate one guarded step through host callbacks."""

from dataclasses import dataclass
import math

from beholder_point_chain import OrientedPointChain, _cross, _dot, _number, _vector
from beholder_point_chain_playback import CapsuleEnvelope
from beholder_point_chain_retraction import RetractionPlan, plan_retraction


MAX_TRACK_POINTS = 65_536  # Must match BP_BeholderPointLeg's structural guard.
MAX_CANDIDATE_POINTS = 1024  # Full-track directed preflight; match its Blueprint guard.
MAX_CANDIDATE_POSES = 129
MAX_CANDIDATE_POINT_COUNT = 256
SOCKET_ORIGIN = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class BlueprintRetractionTrack:
    points: tuple[tuple[float, float, float], ...]
    point_count: int
    pose_count: int


def pack_retraction_track(plan, *, ready, runtime_point_count, current_points,
                          reverse=False):
    """Use the exact points returned by GetSocketRetractionPoints.

    Packing only: neither the incoming plan nor this output certifies clearance,
    orientation readback, timing, ownership, or permission to move the actor.
    """
    if type(ready) is not bool or not ready:
        raise ValueError("The Blueprint leg must report ready")
    if type(runtime_point_count) is not int or runtime_point_count < 2:
        raise ValueError("Valid Blueprint point count required")
    if type(plan) is not RetractionPlan or not plan.steps or type(reverse) is not bool:
        raise ValueError("Nonempty retraction plan and explicit direction required")
    if len(plan.steps) * runtime_point_count > MAX_TRACK_POINTS:
        raise ValueError("Track exceeds Blueprint point budget")

    ordered = reversed(plan.steps) if reverse else iter(plan.steps)
    flattened = []
    initial = tuple(_vector(point, "Blueprint current point") for point in current_points)
    for index, step in enumerate(ordered):
        points = tuple(_vector(point, "planned point") for point in step.pose.layout.points)
        if len(points) != runtime_point_count or points[0] != SOCKET_ORIGIN:
            raise ValueError("Planned pose does not match the Blueprint count or socket origin")
        if index == 0 and points != initial:
            raise ValueError("First planned pose differs from the reported Blueprint points")
        if points[-1] == points[-2] and any(point != SOCKET_ORIGIN for point in points):
            raise ValueError("Last section may collapse only at the seated pose")
        flattened.extend(points)

    return BlueprintRetractionTrack(tuple(flattened), runtime_point_count, len(plan.steps))


@dataclass(frozen=True)
class TrackStepResult:
    status: str
    pose_index: int
    blocked_envelope: CapsuleEnvelope | None = None


def _axis_between(a, b):
    delta = tuple(y - x for x, y in zip(a, b))
    length = math.hypot(*delta)
    if not math.isfinite(length):
        raise ValueError("Nonfinite section axis")
    return None if length == 0.0 else tuple(d / length for d in delta)


def _bend_angle(a, b):
    return math.atan2(math.hypot(*_cross(a, b)), _dot(a, b))


def _interpolate_pose(before, after, fraction):
    return tuple(a if a == b else tuple(x * (1.0 - fraction) + y * fraction
                                        for x, y in zip(a, b))
                 for a, b in zip(before, after))


def require_waypoint_bend_limit(track, max_joint_bend_degrees):
    """Reject the first over-limit waypoint before timed playback starts.

    Check neighboring nonzero sections, preserving their original indices for
    diagnostics. Interval admission still belongs to the per-step gate.
    """
    bend = _number(max_joint_bend_degrees, "maximum joint bend")
    if not 0.0 <= bend <= 180.0:
        raise ValueError("Maximum joint bend must be in [0, 180] degrees")
    n = track.point_count
    limit = math.radians(bend)
    for pose_index in range(track.pose_count):
        offset = pose_index * n
        points = tuple(_vector(p, "waypoint point") for p in track.points[offset:offset + n])
        previous = None
        for section_index, (start, end) in enumerate(zip(points, points[1:])):
            axis = _axis_between(start, end)
            if axis is None:
                continue
            if previous is not None:
                other_index, other_axis = previous
                angle = _bend_angle(other_axis, axis)
                if angle > limit:
                    raise ValueError(
                        f"Waypoint {pose_index}, sections {other_index}/{section_index}: "
                        f"bend {math.degrees(angle):.9g}° exceeds limit {bend:.9g}°"
                    )
            previous = (section_index, axis)


def _joint_bends_fit(before, after, max_angle):
    """Conservative bend bound for linear interpolation of section endpoints."""
    active = []
    start_axes, end_axes = [], []
    for i in range(len(before) - 1):
        old = _axis_between(before[i], before[i + 1])
        new = _axis_between(after[i], after[i + 1])
        if old is not None:
            start_axes.append(old)
        if new is not None:
            end_axes.append(new)
        if old is None and new is None:
            continue  # This section is collapsed throughout the interval.
        if old is None or new is None:
            # A linearly growing/shrinking displacement has constant direction
            # on the open interval even if one endpoint pose has zero length.
            axis = old if old is not None else new
            active.append((axis, axis, 0.0))
        else:
            if 1.0 + _dot(old, new) <= 1e-8:
                return False  # Axis may vanish or reverse; do not bridge it.
            active.append((old, new, _bend_angle(old, new)))

    # A section that disappears only at a boundary can create a new bend
    # between the two remaining nonzero sections in that exact pose.
    for axes in (start_axes, end_axes):
        if any(_bend_angle(a, b) > max_angle for a, b in zip(axes, axes[1:])):
            return False

    for (a0, a1, swing_a), (b0, b1, swing_b) in zip(active, active[1:]):
        start, end = _bend_angle(a0, b0), _bend_angle(a1, b1)
        # Each moving axis stays between its endpoint directions on the minor
        # arc. Bound the joint angle by triangle inequality from either end.
        bound = min(math.pi, min(start, end) + swing_a + swing_b)
        if max(start, end, bound) > max_angle:
            return False
    return True


def require_track_bend_limit(track, max_joint_bend_degrees):
    """Check the waypoints and bound the bend over every linear transition.

    At most four levels of bisection per transition. Subdivision is analytical:
    it doesn't add waypoints, query the world or alter the playback clock.
    """
    require_waypoint_bend_limit(track, max_joint_bend_degrees)
    n = track.point_count
    limit = math.radians(max_joint_bend_degrees)
    for edge in range(track.pose_count - 1):
        offset = edge * n
        before = track.points[offset:offset + n]
        after = track.points[offset + n:offset + 2 * n]
        if _joint_bends_fit(before, after, limit):
            continue
        # Reject reversal on the original interval before subdividing. An
        # intermediate zero must not disguise a reversal as shrink/regrow.
        for i in range(n - 1):
            old = _axis_between(before[i], before[i + 1])
            new = _axis_between(after[i], after[i + 1])
            if old is not None and new is not None and 1.0 + _dot(old, new) <= 1e-8:
                raise ValueError(f"Transition {edge}->{edge + 1}: section {i} reverses or nearly reverses")

        pending = [(0.0, before, 1.0, after, 0)]
        while pending:
            t0, left, t1, right, depth = pending.pop()
            if depth and _joint_bends_fit(left, right, limit):
                continue
            if depth == 4:
                raise ValueError(f"Transition {edge}->{edge + 1}: bend not confirmed at {t0:g}..{t1:g}")
            mid_t = (t0 + t1) * 0.5
            middle = _interpolate_pose(before, after, mid_t)
            if any(middle[i] == middle[i + 1]
                   and (before[i] != before[i + 1] or after[i] != after[i + 1])
                   for i in range(n - 1)):
                raise ValueError(f"Transition {edge}->{edge + 1}: section collapsed at fraction {mid_t:g}")
            pending.append((mid_t, middle, t1, right, depth + 1))
            pending.append((t0, left, mid_t, middle, depth + 1))


def _edge_envelopes(before, after, diameters, eye):
    # During linear motion every centerline point stays within the maximum
    # endpoint displacement of the old centerline. Add the cylinder radius.
    for i, diameter in enumerate(diameters):
        if before[i] == before[i + 1] and after[i] == after[i + 1]:
            continue
        radius = diameter * 0.5 + max(math.dist(before[j], after[j]) for j in (i, i + 1))
        if not math.isfinite(radius) or radius <= 0.0:
            raise ValueError("Section envelope radius is not representable")
        yield CapsuleEnvelope(before[i], before[i + 1], radius, i)
    yield CapsuleEnvelope(before[-1], after[-1], eye, None)


class _BlockedAlignment(ValueError):
    pass


def prepare_blueprint_retraction_track(start, *, body_center, mode, section_order=None,
                                       alignment="tip_only", max_joint_bend_degrees=None,
                                       preflight=None, eye_radius_cm=None, max_preflight_queries=512,
                                       preflight_split_depth=2,
                                       **planner_options):
    """Choose a candidate; optional preflight calls read-only clearance queries.

    The callback must return True for clear, False for blocked, and None for
    unknown. Unknown or exhausted budget aborts selection, not just a candidate.
    A blocked section enclosure can be refined by bisecting its interval.
    The budget is shared across all subdivisions and both auto candidates.
    There is no dispatch.
    """
    if alignment not in ("tip_only", "whole_chain", "auto"):
        raise ValueError("Expected tip_only, whole_chain or auto alignment")
    bend = None
    if max_joint_bend_degrees is not None:
        bend = _number(max_joint_bend_degrees, "maximum joint bend")
        if not 0.0 <= bend <= 180.0:
            raise ValueError("Maximum joint bend must be in [0, 180] degrees")
    elif alignment == "auto":
        raise ValueError("Auto alignment requires an explicit maximum joint bend")

    if preflight is not None:
        if not callable(preflight):
            raise ValueError("Preflight must be a clearance callback")
        eye = _number(eye_radius_cm, "preflight eye radius")
        if eye <= 0 or type(max_preflight_queries) is not int or max_preflight_queries < 1:
            raise ValueError("Positive eye radius and query budget required")
        if type(preflight_split_depth) is not int or not 0 <= preflight_split_depth <= 4:
            raise ValueError("Preflight split depth must be an integer from 0 to 4")
    elif eye_radius_cm is not None:
        raise ValueError("Preflight eye radius requires a clearance callback")

    queries = 0

    def check_clearance(track, diameters):
        nonlocal queries
        n = track.point_count
        for i in range(track.pose_count - 1):
            before = track.points[i * n:(i + 1) * n]
            after = track.points[(i + 1) * n:(i + 2) * n]
            pending = [(0.0, before, 1.0, after, 0)]
            while pending:
                t0, left, t1, right, depth = pending.pop()
                for envelope in _edge_envelopes(left, right, diameters, eye):
                    section = envelope.section_index
                    part = "eye" if section is None else f"section {section}"
                    where = f"transition {i}->{i + 1}, fraction {t0:g}..{t1:g}, {part}"
                    if queries >= max_preflight_queries:
                        raise RuntimeError(f"Clearance preflight budget exhausted at {where}")
                    queries += 1
                    result = preflight(envelope)
                    if result is True:
                        continue
                    if result is not False:
                        raise RuntimeError(f"Clearance preflight unknown at {where}")
                    # An eye capsule already represents the full straight
                    # sweep exactly. Only section envelopes gain from splitting.
                    if section is None or depth == preflight_split_depth:
                        raise _BlockedAlignment(f"Clearance preflight blocked at {where}")
                    mid_t = (t0 + t1) * 0.5
                    middle = _interpolate_pose(before, after, mid_t)
                    if middle == left or middle == right:
                        raise _BlockedAlignment(f"Blocked interval cannot be split at {where}")
                    pending.append((mid_t, middle, t1, right, depth + 1))
                    pending.append((t0, left, mid_t, middle, depth + 1))
                    break  # Both halves must pass; this coarse interval is unresolved.

    def candidate(strategy):
        plan = plan_retraction(start, socket_center=SOCKET_ORIGIN, body_center=body_center,
                               mode=mode, section_order=section_order, alignment=strategy,
                               **planner_options)
        track = pack_retraction_track(plan, ready=True,
                                     runtime_point_count=start.layout.dimensions.point_count,
                                     current_points=start.layout.points)
        if bend is not None:
            require_track_bend_limit(track, bend)
        return plan, track

    if alignment != "auto":
        candidates = (alignment,)
    else:
        candidates = ("tip_only", "whole_chain")

    failures = []
    for strategy in candidates:
        try:
            plan, track = candidate(strategy)
        except ValueError as error:
            failures.append(f"{strategy}: {error}")
            continue
        if preflight is not None:
            try:
                check_clearance(track, start.layout.dimensions.diameters_cm)
            except _BlockedAlignment as error:
                failures.append(f"{strategy}: {error}")
                continue
        return plan, track
    raise ValueError("No admissible alignment. " + "; ".join(failures))


def prepare_blueprint_retraction_candidates(start, *, body_center, mode,
                                            max_joint_bend_degrees, shortening_steps,
                                            section_order=None, max_alignment_step_degrees=10.0):
    """Prepare (primary, alternate) plan/track pairs for the Blueprint selector.

    Both start at pose zero of the same snapshot. There is no clearance query,
    selection or dispatch here. If either track cannot be prepared within the
    full-route Blueprint budget, return neither rather than truncate it.
    """
    if type(start) is not OrientedPointChain:
        raise ValueError("Oriented point-chain snapshot required")
    n = start.layout.dimensions.point_count
    if not 2 <= n <= MAX_CANDIDATE_POINT_COUNT:
        raise ValueError("Blueprint candidate point count must be in [2, 256]")
    limit = _number(max_joint_bend_degrees, "maximum joint bend")
    if not 0.0 <= limit <= 180.0:
        raise ValueError("Maximum joint bend must be in [0, 180] degrees")
    body = _vector(body_center, "body center")
    order = None if section_order is None else tuple(section_order)
    budget = min(MAX_CANDIDATE_POSES, MAX_CANDIDATE_POINTS // n)
    candidates = []
    for strategy in ("tip_only", "whole_chain"):
        try:
            plan, track = prepare_blueprint_retraction_track(
                start, body_center=body, mode=mode, section_order=order,
                alignment=strategy, max_joint_bend_degrees=limit,
                max_alignment_step_degrees=max_alignment_step_degrees,
                shortening_steps=shortening_steps, max_waypoints=budget,
            )
            if not 2 <= track.pose_count <= budget:
                raise ValueError("Candidate needs at least two poses and must fit the Blueprint budget")
        except ValueError as error:
            raise ValueError(f"Cannot prepare Blueprint candidate {strategy}: {error}") from error
        candidates.append((plan, track))
    return tuple(candidates)


def advance_checked_track_edge(track, pose_index, *, section_diameters_cm,
                               eye_radius_cm, max_joint_bend_degrees,
                               read_points, is_clear, advance):
    """Offer one exact waypoint to Blueprint after a fresh clearance check.

    All callbacks must run synchronously for the SAME leg and scene. read_points
    returns (Ready, PointCount, CurrentPoints) and advance(points, index) returns
    (Accepted, NextPoseIndex). Pass dimensions of the actual assembled leg,
    not design defaults. Geometry is leg-local and assumes linear motion of
    each pair of endpoints between the two poses with the eye at the last one.

    A dispatch/readback mismatch raises: stop, don't blindly retry or reset the
    actor. This is not a rollback or an atomic collision-world transaction.
    """
    if type(track) is not BlueprintRetractionTrack or type(pose_index) is not int:
        raise ValueError("A packed Blueprint track and integer cursor are required")
    n = track.point_count
    if (type(n) is not int or n < 2 or type(track.pose_count) is not int
            or not 0 <= pose_index < track.pose_count
            or len(track.points) != n * track.pose_count
            or len(track.points) > MAX_TRACK_POINTS):
        raise ValueError("Invalid Blueprint track shape or cursor")
    if not all(callable(cb) for cb in (read_points, is_clear, advance)):
        raise ValueError("Explicit read, clearance, and advance callbacks required")

    def snapshot():
        ready, count, points = read_points()
        return ready is True and type(count) is int and count == n, tuple(
            _vector(p, "reported Blueprint point") for p in points
        )

    offset = pose_index * n
    before = tuple(_vector(p, "track point") for p in track.points[offset:offset + n])
    if snapshot() != (True, before):
        return TrackStepResult("stale", pose_index)
    if pose_index + 1 == track.pose_count:
        return TrackStepResult("finished", pose_index)
    after = tuple(_vector(p, "track point") for p in track.points[offset + n:offset + 2 * n])
    if before[0] != SOCKET_ORIGIN or after[0] != SOCKET_ORIGIN:
        raise ValueError("The checked edge must keep the root at the socket origin")
    bend = _number(max_joint_bend_degrees, "maximum joint bend")
    if not 0.0 <= bend <= 180.0:
        raise ValueError("Maximum joint bend must be in [0, 180] degrees")
    if not _joint_bends_fit(before, after, math.radians(bend)):
        return TrackStepResult("bend_not_confirmed", pose_index)
    diameters = tuple(_number(d, "section diameter") for d in section_diameters_cm)
    eye = _number(eye_radius_cm, "eye radius")
    if len(diameters) != n - 1 or any(d <= 0.0 for d in diameters) or eye <= 0.0:
        raise ValueError("Positive diameters for all sections and eye radius required")

    for envelope in _edge_envelopes(before, after, diameters, eye):
        if is_clear(envelope) is not True:
            return TrackStepResult("clearance_not_confirmed", pose_index, envelope)

    if snapshot() != (True, before):
        return TrackStepResult("stale", pose_index)
    accepted, next_index = advance(track.points, pose_index)
    if accepted is False and type(next_index) is int and next_index == pose_index:
        if snapshot() != (True, before):
            raise RuntimeError("Blueprint refused after changing or invalidating its published pose; stop")
        return TrackStepResult("refused", pose_index)
    if (accepted is not True or type(next_index) is not int or next_index != pose_index + 1
            or snapshot() != (True, after)):
        raise RuntimeError("Blueprint advance/readback mismatch; stop without retry")
    return TrackStepResult("advanced", next_index)

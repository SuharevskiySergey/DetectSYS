"""Pure retraction waypoints for the point-chain prototype; not a UE driver.

Geometry only. Waypoints and their reverse are NOT cleared for playback:
obstacle/eye checks, joint limits, timing and load transfer belong to the host.
"""

from dataclasses import dataclass
import math

from beholder_point_chain import (
    OrientedPointChain, _cross, _dot, _number, _vector, propose_oriented_chain,
)


@dataclass(frozen=True)
class RetractionStep:
    phase: str
    pose: OrientedPointChain


@dataclass(frozen=True)
class RetractionPlan:
    steps: tuple[RetractionStep, ...]
    alignment: str = "tip_only"

    @property
    def extension_poses(self):
        """Reverse poses, starting at the seated pose with its retained frame."""
        return tuple(step.pose for step in reversed(self.steps))


def _angle(a, b):
    return math.atan2(math.hypot(*_cross(a, b)), _dot(a, b))


def _unit(v):
    length = math.hypot(*v)
    if not math.isfinite(length) or length == 0.0:
        raise ValueError("Undefined direction")
    return tuple(x / length for x in v)


def _arc_axes(start, end, count):
    angle = _angle(start, end)
    if angle == 0.0:
        return (end,)
    tangent = _unit(_cross(_unit(_cross(start, end)), start))
    return tuple(tuple(math.cos(angle * i / count) * a
                       + math.sin(angle * i / count) * b
                       for a, b in zip(start, tangent))
                 for i in range(1, count)) + (end,)


def _rotate_chain_about_socket(points, socket, start_axis, target_axis):
    """Apply one common shortest rotation, keeping the socket point exact."""
    swing = _cross(start_axis, target_axis)
    denominator = 1.0 + _dot(start_axis, target_axis)
    if denominator <= 1e-8:
        raise ValueError("Whole-chain alignment requires an intermediate axis")
    result = [socket]
    for point in points[1:]:
        if point == socket:
            result.append(socket)
            continue
        relative = tuple(p - c for p, c in zip(point, socket))
        first = _cross(swing, relative)
        second = _cross(swing, first)
        result.append(tuple(c + (v + u + w / denominator)
                            for c, v, u, w in zip(socket, relative, first, second)))
    return tuple(result)


def plan_retraction(start, *, socket_center, body_center, mode,
                    section_order=None, max_alignment_step_degrees=10.0,
                    shortening_steps=8, max_waypoints=4096, alignment="tip_only"):
    """Make a bounded, all-or-refuse plan from a valid oriented snapshot.

    Centers and points share one leg-local frame. Normal mode requires an
    explicit permutation of all section indices, ending with the last section.
    Emergency mode scales all displacements together. No default normal order.
    Whole-chain alignment rotates all points together at each alignment waypoint;
    it is not a sweep-clearance check or a body rotation.
    """
    if type(start) is not OrientedPointChain:
        raise ValueError("Oriented point-chain snapshot required")
    if alignment not in ("tip_only", "whole_chain"):
        raise ValueError("Expected tip_only or whole_chain alignment")
    socket = _vector(socket_center, "socket_center")
    body = _vector(body_center, "body_center")
    radial = _unit(tuple(s - b for s, b in zip(socket, body)))
    if start.layout.points[0] != socket:
        raise ValueError("Root must already be at socket center; no snap")
    if type(shortening_steps) is not int or shortening_steps < 1:
        raise ValueError("Positive integer shortening_steps required")
    if type(max_waypoints) is not int or max_waypoints < 1:
        raise ValueError("Positive integer max_waypoints required")
    max_step = math.radians(_number(max_alignment_step_degrees, "alignment step"))
    if not 0.0 < max_step <= math.pi / 2:
        raise ValueError("Alignment step must be in (0, 90] degrees")
    sections = start.layout.sections
    last = len(sections) - 1
    if mode == "normal":
        if (not isinstance(section_order, (list, tuple))
                or len(section_order) != len(sections)
                or any(type(i) is not int for i in section_order)
                or set(section_order) != set(range(len(sections)))
                or section_order[-1] != last):
            raise ValueError("Normal mode needs a section permutation ending at the tip")
    elif mode != "emergency" or section_order is not None:
        raise ValueError("Expected normal or emergency; emergency has no order")

    steps = [RetractionStep("start", start)]
    current = start
    alignment_tolerance = 1e-10  # radians; arithmetic admission, not art tolerance

    def append(phase, points):
        nonlocal current
        if len(steps) >= max_waypoints:
            raise ValueError("Retraction waypoint budget exceeded")
        pose = propose_oriented_chain(current, tuple(points))
        if not pose.layout.sections[-1].visible and pose.layout.chain_length_cm > 0.0:
            raise ValueError("Last section collapsed before the rest of the chain")
        if phase != "align" and _angle(pose.head_mount_frame.axis, radial) > alignment_tolerance:
            raise ValueError("Computed tip direction lost socket alignment")
        steps.append(RetractionStep(phase, pose))
        current = pose

    if start.layout.chain_length_cm == 0.0:
        if (_angle(start.head_mount_frame.axis, radial) > alignment_tolerance
                or any(point != socket for point in start.layout.points)):
            raise ValueError("Supplied seated pose must already match the socket")
        return RetractionPlan(tuple(steps), alignment)
    if not sections[-1].visible:
        raise ValueError("An extended chain requires a positive last section")

    # Align with the last segment still extended. Near antiparallel, use the
    # supplied frame's transverse direction as an explicit intermediate axis.
    axis = start.head_mount_frame.axis
    legs = ((axis, start.head_mount_frame.transverse),
            (start.head_mount_frame.transverse, radial)) if 1 + _dot(axis, radial) <= 1e-8 else ((axis, radial),)
    arc_counts = []
    for a, b in legs:
        needed = _angle(a, b) / max_step
        if not math.isfinite(needed) or needed > max_waypoints:
            raise ValueError("Retraction waypoint budget exceeded")
        arc_counts.append(max(1, math.ceil(needed)) if a != b else 0)
    groups = (sum(s.visible for s in sections) if mode == "normal" else 1)
    if 1 + sum(arc_counts) + groups * shortening_steps > max_waypoints:
        raise ValueError("Retraction waypoint budget exceeded")
    prefix = start.layout.points[:-1]
    for (a, b), count in zip(legs, arc_counts):
        if not count:
            continue
        arc_start_points = current.layout.points
        for direction in _arc_axes(a, b, count):
            if alignment == "whole_chain":
                append("align", _rotate_chain_about_socket(arc_start_points, socket, a, direction))
            else:
                end = tuple(p + sections[-1].length_cm * d for p, d in zip(prefix[-1], direction))
                append("align", (*prefix, end))
    if _angle(current.head_mount_frame.axis, radial) > alignment_tolerance:
        raise ValueError("Unable to align last section at the available point precision")

    deltas = tuple(tuple(b - a for a, b in zip(s.start, s.end)) for s in current.layout.sections)
    active = tuple(i for i, s in enumerate(current.layout.sections) if s.visible)
    phases = ((i,) for i in section_order if i in active) if mode == "normal" else (active,)
    factors = [1.0] * len(deltas)
    for group in phases:
        for step in range(1, shortening_steps + 1):
            for i in group:
                factors[i] = (shortening_steps - step) / shortening_steps
            points = [socket]
            for factor, delta in zip(factors, deltas):
                points.append(tuple(p + factor * d for p, d in zip(points[-1], delta)))
            if any(factors[i] > 0.0 and points[i] == points[i + 1] for i in active):
                raise ValueError("Computed section lost positive length before its endpoint")
            seated = all(p == socket for p in points)
            append("seated" if seated else "shorten", points)
    return RetractionPlan(tuple(steps), alignment)

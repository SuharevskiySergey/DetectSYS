"""Offline two-section withdrawal diagnostic with no execution interface."""

from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector
from beholder_point_chain_face_separation import (
    ChainPlaneEyeReference, FixedRootFaceReference, review_chain_plane_escape_with_tip_eye,
    review_fixed_root_face_separation,
)


@dataclass(frozen=True)
class EscapeBox:
    component_id: str
    minimum: tuple[float, float, float]
    maximum: tuple[float, float, float]


@dataclass(frozen=True)
class EscapeSweepCell:
    part: int | str
    time_interval: tuple[float, float]
    axis_interval: tuple[float, float] | None
    minimum: tuple[float, float, float]
    maximum: tuple[float, float, float]


@dataclass(frozen=True)
class EscapeCandidateReview:
    verdict: str
    chain: ChainPlaneEyeReference
    contact: FixedRootFaceReference
    blocked_by: str | None = None
    blocked_part: int | str | None = None
    blocked_interval: tuple[float, float] | None = None
    # Full plan only when the whole model passed. A blocked report is not a partial plan.
    sweep_cells: tuple[EscapeSweepCell, ...] = ()


def review_two_section_escape(*, points, lift_cm, diameters_cm, eye_radius_cm,
                              max_length_cm, max_bend_degrees, margin_cm,
                              contact_box, other_boxes, sweep_subdivisions=1):
    """Review one selected pair plus all supplied blocker boxes; never authorize motion.

    The root section is the sole admitted initial contact. Other parts must
    start clear of its face's entire half-space. Every other stationary box is
    checked against conservative continuous swept bounds; an intersection of
    bounds is an unconfirmed path, not proof of collision. Caller-supplied
    boxes are synthetic geometry, not live component identities or scene coverage.
    Each subdivision covers an interval of time and an interval along the
    section axis, not just the corner poses. The default is one coarse bound.
    """
    if not isinstance(points, (tuple, list)) or len(points) != 3 or not isinstance(other_boxes, (tuple, list)):
        raise ValueError("Expected exactly three points and an explicit other-box inventory")
    if type(sweep_subdivisions) is not int or not 1 <= sweep_subdivisions <= 16:
        raise ValueError("Expected between 1 and 16 sweep subdivisions")
    ps = tuple(_vector(p, "chain point") for p in points)
    margin = _number(margin_cm, "margin")

    def admit_box(box):
        if type(box) is not EscapeBox or type(box.component_id) is not str or not box.component_id.strip():
            raise ValueError("Expected a named blocker component")
        lo, hi = _vector(box.minimum, "box minimum"), _vector(box.maximum, "box maximum")
        if any(a >= b for a, b in zip(lo, hi)):
            raise ValueError("Expected positive box extents")
        return EscapeBox(box.component_id, lo, hi)

    contact_box = admit_box(contact_box)
    blockers = tuple(admit_box(b) for b in other_boxes)
    if len({b.component_id for b in (contact_box, *blockers)}) != 1 + len(blockers):
        raise ValueError("Duplicate component identity")
    chain = review_chain_plane_escape_with_tip_eye(
        points=ps, lifts_cm=(0, lift_cm, 0), diameters_cm=diameters_cm, plane_y=contact_box.maximum[1],
        max_length_cm=max_length_cm, max_bend_degrees=max_bend_degrees,
        margin_cm=margin, eye_radius_cm=eye_radius_cm,
    )
    if chain.chain.sections[1].initial_gap_cm <= margin:
        raise ValueError("Second section is not initially clear of the source face")
    contact = review_fixed_root_face_separation(
        root=ps[0], joint=ps[1], tip=ps[2], lift_cm=lift_cm, diameter_cm=diameters_cm[0],
        box_min=contact_box.minimum, box_max=contact_box.maximum, margin_cm=margin,
        max_length_cm=max_length_cm, max_bend_degrees=max_bend_degrees,
    )
    cells = []

    def review_cell(part, vertices, radius, interval, axis_interval):
        lo = tuple(math.nextafter(min(v[k] for v in vertices) - radius - margin, -math.inf) for k in range(3))
        hi = tuple(math.nextafter(max(v[k] for v in vertices) + radius + margin, math.inf) for k in range(3))
        if not all(map(math.isfinite, lo + hi)):
            raise ValueError("Nonfinite swept bounds")
        for box in blockers:
            if all(a <= d and c <= b for a, b, c, d in zip(lo, hi, box.minimum, box.maximum)):
                return EscapeCandidateReview("PREDICTED_BLOCK", chain, contact, box.component_id, part, interval)
        cells.append(EscapeSweepCell(part, interval, axis_interval, lo, hi))
        return None

    j = ps[1]
    lift = float(lift_cm)
    n = sweep_subdivisions
    for part, fixed in enumerate((ps[0], ps[2])):
        radius = float(diameters_cm[part]) / 2
        for step in range(n):
            interval = (step / n, (step + 1) / n)
            for span in range(n):
                axis_interval = (span / n, (span + 1) / n)
                # The centerline is bilinear in time t and axis fraction u.
                # Each entire cell lies in the convex hull of its four corners.
                vertices = tuple(((1 - u) * fixed[0] + u * j[0],
                                  (1 - u) * fixed[1] + u * (j[1] + lift * t), j[2])
                                 for t in interval for u in axis_interval)
                result = review_cell(part, vertices, radius, interval, axis_interval)
                if result is not None:
                    return result
    result = review_cell("eye", (ps[2],), float(eye_radius_cm), (0.0, 1.0), None)
    if result is not None:
        return result
    return EscapeCandidateReview("MODEL_ONLY", chain, contact, sweep_cells=tuple(cells))

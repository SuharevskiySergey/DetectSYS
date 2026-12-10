"""Offline review of a convex source hull against one axis-aligned box face."""

from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector


@dataclass(frozen=True)
class SourceFaceHullReview:
    initial_depth_cm: float
    final_gap_cm: float
    vertex_count: int


def review_source_face_hull(*, vertices, fixed_end, initial_length_cm, lift_cm,
                            box_min, box_max, margin_cm):
    """Review one supplied hull, not the live source pair or scene clearance.

    Each vertex is (axial fraction in [0,1], initial Y offset, Z offset) in
    the world-aligned start frame. The section length changes as its free end
    lifts along +Y. The radial axes turn only about +Z, with no additional roll.
    Vertices must describe the physical convex hull, not the render mesh.
    This function does not authenticate those inputs or authorize an exception.
    """
    if not isinstance(vertices, (tuple, list)) or not 4 <= len(vertices) <= 256:
        raise ValueError("Expected a bounded, complete vertex list for one convex hull")
    hull = tuple(_vector(v, "hull vertex") for v in vertices)
    root = _vector(fixed_end, "fixed end")
    lo, hi = _vector(box_min, "box min"), _vector(box_max, "box max")
    a, lift, margin = (_number(v, name) for v, name in
                       ((initial_length_cm, "initial length"), (lift_cm, "lift"), (margin_cm, "margin")))
    if min(a, lift, margin) <= 0 or any(x >= y for x, y in zip(lo, hi)):
        raise ValueError("Expected a positive planar lift, margin and box extents")
    u, y, z = zip(*hull)
    if min(u) != 0 or max(u) != 1 or not min(y) < 0 < max(y) or not min(z) < 0 < max(z):
        raise ValueError("Hull must span both ends and both radial axes")

    distance = root[1] - hi[1]
    radial_y = max(abs(v) for v in y)
    depth = -(distance + min(y))
    length = math.hypot(a, lift)
    if not math.isfinite(length):
        raise ValueError("Unrepresentable final section length")
    cosine = a / length
    final_gap = min(distance + q * lift + v * cosine for q, v, _ in hull)
    # The X/Z footprint stays away from face edges. The lowest penetrating
    # vertex has negative radial Y: q*h grows and negative Y*cos(h) rises.
    # Positive radial Y vertices cannot penetrate because distance > 0.
    margins = (root[0] - lo[0] - radial_y, hi[0] - root[0] - a - radial_y,
               root[2] - lo[2] + min(z), hi[2] - root[2] - max(z),
               root[1] - lo[1] + min(y), distance, depth, final_gap)
    if not all(math.isfinite(v) and v > margin for v in margins):
        raise ValueError("Single-face contact and separated finish not established for this hull")
    return SourceFaceHullReview(depth, final_gap, len(hull))

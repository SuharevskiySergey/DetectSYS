"""Unexecuted closed-tip geometry reviewer; no Unreal, I/O or application.

Caller supplies actual closed-pose landmarks in ONE common frame. Historical
fixture-derived inputs remain model evidence, not fresh skinned mesh evidence.
Tolerances are mandatory caller choices, not artistic acceptance defaults.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ClosedTipReview:
    max_attachment_error: float
    max_tip_separation: float
    max_tip_axis_distance: float
    min_tip_height_above_pole: float
    attachments_within_budget: bool
    tips_within_budget: bool
    tips_above_pole: bool


def _point(value, name):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(name + " must contain three coordinates")
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in value):
        raise ValueError(name + " must be numeric")
    result = tuple(float(v) for v in value)
    if not all(math.isfinite(v) for v in result):
        raise ValueError(name + " must be finite")
    return result


def review_closed_tips(contacts, tips, pole, closed_direction, *,
                       attachment_tolerance, tip_tolerance):
    """Measure closed landmarks without moving/projecting/averaging any tip.

    Axis passes through pole in the explicit unit closed_direction. Positive
    signed height puts a tip beyond the outer-sphere pole. Pairwise distances
    determine convergence, independently of attachment-point convergence.
    Does not certify tetrahedron faces, skin, seams, visibility or collisions.
    """
    for values, name in ((contacts, "contacts"), (tips, "tips")):
        if not isinstance(values, (tuple, list)) or len(values) != 3:
            raise ValueError("Exactly three " + name + " required")
    contacts = tuple(_point(p, "contact") for p in contacts)
    tips = tuple(_point(p, "tip") for p in tips)
    pole = _point(pole, "pole")
    direction = _point(closed_direction, "closed_direction")
    if abs(math.hypot(*direction) - 1.0) > 1e-12:
        raise ValueError("Unit closed_direction required; no normalization")
    budgets = (attachment_tolerance, tip_tolerance)
    if any(isinstance(v, bool) or not isinstance(v, (int, float))
           or not math.isfinite(v) or v < 0 for v in budgets):
        raise ValueError("Explicit finite nonnegative tolerances required")
    attachment_error = max(math.dist(p, pole) for p in contacts)
    separation = max(math.dist(tips[i], tips[j])
                     for i, j in ((0, 1), (0, 2), (1, 2)))
    heights, axis_distances = [], []
    for tip in tips:
        delta = tuple(t - p for t, p in zip(tip, pole))
        height = math.fsum(v * n for v, n in zip(delta, direction))
        heights.append(height)
        axis_distances.append(math.hypot(*(v - height * n
                                          for v, n in zip(delta, direction))))
    metrics = (attachment_error, separation, *heights, *axis_distances)
    if not all(math.isfinite(v) for v in metrics):
        raise ValueError("Nonfinite derived geometry")
    return ClosedTipReview(
        attachment_error, separation, max(axis_distances), min(heights),
        attachment_error <= attachment_tolerance,
        separation <= tip_tolerance,
        min(heights) > 0.0,
    )

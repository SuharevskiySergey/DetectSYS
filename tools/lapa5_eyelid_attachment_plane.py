"""Unexecuted standalone sphere/three-attachment-plane candidate.

No Unreal, asset I/O, production caller, point projection or closed-pose fallback.
Inputs share one coordinate frame; distances use that frame's units.
"""

from dataclasses import dataclass
import math
from numbers import Real


@dataclass(frozen=True)
class AttachmentCircle:
    normal: tuple
    center: tuple
    radius: float
    signed_plane_distance: float
    aperture_radians: float
    max_sphere_residual_relative: float
    max_plane_residual_relative: float
    triangle_quality: float


def _finite(value, name):
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError(name + " must be a finite real")
    try:
        value = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError(name + " must be a finite real") from exc
    if not math.isfinite(value):
        raise ValueError(name + " must be a finite real")
    return value


def _vector(value, name):
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(name + " must have three coordinates")
    return tuple(_finite(v, name) for v in value)


def _dot(a, b):
    return math.fsum(x * y for x, y in zip(a, b))


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def circle_from_attachments(points, sphere_center, sphere_radius, side_reference,
                            sphere_tolerance=1e-6, degeneracy_tolerance=1e-10):
    """Derive an oriented plane/circle without changing the input landmarks.

    side_reference is a nonzero direction, not a position. Choose its hemisphere
    continuously at the host; near-perpendicular orientation is refused rather
    than silently flipping the eyelid's closed side. Aperture acos(d/R) describes
    the cap about the returned normal, NOT an approved gameplay Opening encoder.

    Tolerances are dimensionless numerical admission parameters, not contact or
    art acceptance. Near closure, ill-conditioned triangles intentionally refuse;
    exact closed fallback and last-valid temporal policy remain unspecified.
    """
    if not isinstance(points, (tuple, list)) or len(points) != 3:
        raise ValueError("Exactly three attachment points required")
    origin = _vector(sphere_center, "sphere_center")
    radius = _finite(sphere_radius, "sphere_radius")
    if radius <= 0.0:
        raise ValueError("sphere_radius must be positive")
    sphere_tol = _finite(sphere_tolerance, "sphere_tolerance")
    degenerate_tol = _finite(degeneracy_tolerance, "degeneracy_tolerance")
    if not 0.0 < sphere_tol <= 1e-3 or not 0.0 < degenerate_tol <= 1e-3:
        raise ValueError("Tolerances must be in (0,0.001]")
    reference = _vector(side_reference, "side_reference")
    ref_scale = max(abs(v) for v in reference)
    if ref_scale == 0.0:
        raise ValueError("Nonzero side_reference required")
    reference = tuple(v / ref_scale for v in reference)
    ref_length = math.hypot(*reference)
    reference = tuple(v / ref_length for v in reference)
    local = []
    for point in points:
        # Refuse finite-input subtraction/division overflow before dot/cross.
        relative = tuple((v - o) / radius for v, o in zip(_vector(point, "point"), origin))
        if not all(math.isfinite(v) for v in relative):
            raise ValueError("Relative coordinate arithmetic is nonfinite")
        if abs(math.hypot(*relative) - 1.0) > sphere_tol:
            raise ValueError("Attachment point is outside sphere tolerance; no projection")
        local.append(relative)
    a, b, c = local
    ab, ac, bc = _sub(b, a), _sub(c, a), _sub(c, b)
    lengths = (math.hypot(*ab), math.hypot(*ac), math.hypot(*bc))
    if min(lengths) <= degenerate_tol:
        raise ValueError("Coincident or near-coincident attachments")
    cross = _cross(ab, ac)
    cross_length = math.hypot(*cross)
    quality = cross_length / (max(lengths) ** 2)
    if quality <= degenerate_tol:
        raise ValueError("Collinear or ill-conditioned attachment plane")
    normal = tuple(v / cross_length for v in cross)
    alignment = _dot(normal, reference)
    if abs(alignment) <= degenerate_tol:
        raise ValueError("Side reference cannot orient this plane reliably")
    if alignment < 0.0:
        normal = tuple(-v for v in normal)
    distance = _dot(normal, a)
    if abs(distance) > 1.0:
        # Sphere tolerance does NOT authorize moving the plane to make a circle.
        raise ValueError("Attachment plane does not intersect nominal sphere")
    plane_residual = max(abs(_dot(normal, point) - distance) for point in local)
    if plane_residual > sphere_tol:
        raise ValueError("Attachment plane residual exceeds tolerance")
    circle_radius = radius * math.sqrt((1.0 - distance) * (1.0 + distance))
    signed_distance = radius * distance
    center = tuple(o + signed_distance * n for o, n in zip(origin, normal))
    if not all(math.isfinite(v) for v in (*center, circle_radius, signed_distance)):
        raise ValueError("Circle output arithmetic is nonfinite")
    return AttachmentCircle(normal, center, circle_radius, signed_distance,
                            math.acos(distance),
                            max(abs(math.hypot(*p) - 1.0) for p in local),
                            plane_residual, quality)

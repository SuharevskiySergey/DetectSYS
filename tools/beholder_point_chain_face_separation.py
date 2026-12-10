"""Source-only controls for ideal cylinder separation from a box's +Y face."""

from dataclasses import dataclass
import math

from beholder_point_chain import _number, _vector


@dataclass(frozen=True)
class FaceSeparationReference:
    initial_face_depth_cm: float
    outward_travel_cm: float
    final_face_gap_cm: float
    exit_fraction: float  # Fraction of the linear translation where depth reaches zero.


@dataclass(frozen=True)
class FixedRootFaceReference:
    initial_face_depth_cm: float
    final_face_gap_cm: float
    exit_fraction: float
    final_lengths_cm: tuple[float, float]
    final_bend_degrees: float


@dataclass(frozen=True)
class ChainSectionPlaneReference:
    index: int
    initial_gap_cm: float  # Signed gap to an infinite plane, not finite-block contact evidence.
    final_gap_cm: float
    final_length_cm: float


@dataclass(frozen=True)
class ChainJointBendReference:
    point_index: int
    peak_degrees: float
    peak_fraction: float


@dataclass(frozen=True)
class ChainPlaneGeometryReference:
    sections: tuple[ChainSectionPlaneReference, ...]
    joints: tuple[ChainJointBendReference, ...]


@dataclass(frozen=True)
class ChainPlaneEyeReference:
    chain: ChainPlaneGeometryReference
    minimum_eye_gap_cm: float  # At t=0; the gap does not decrease.
    final_eye_gap_cm: float


def review_box_face_separation(*, start_center, end_center, length_cm, diameter_cm,
                               box_min, box_max, margin_cm):
    """Compare one analytic pair, never authorize movement of a chain.

    All inputs share one frame. The cylinder has fixed +X axis and dimensions;
    the box is axis-aligned and stationary. Only translation in +Y is admitted.
    The entire projected cylinder must fit inside the face, away from its edges,
    and must initially straddle the near face without reaching the far face.
    The explicit margin keeps borderline results out of this control; it is not
    a bound on Unreal collision error. The returned depth is along +Y, not MTD.
    """
    a, b = _vector(start_center, "start center"), _vector(end_center, "end center")
    lo, hi = _vector(box_min, "box min"), _vector(box_max, "box max")
    length = _number(length_cm, "cylinder length")
    diameter = _number(diameter_cm, "cylinder diameter")
    margin = _number(margin_cm, "face margin")
    if min(length, diameter, margin) <= 0 or any(x >= y for x, y in zip(lo, hi)):
        raise ValueError("Positive cylinder, box and margin required")
    if a[0] != b[0] or a[2] != b[2] or b[1] <= a[1]:
        raise ValueError("Only fixed-axis translation along +Y is admitted")

    # Rebase against the finite face before comparing small lengths.
    x, y, z = (p - q for p, q in zip(a, hi))
    sx, sy, sz = (p - q for p, q in zip(hi, lo))
    travel = b[1] - a[1]
    radius, half = diameter * 0.5, length * 0.5
    depth, gap = radius - y, (b[1] - hi[1]) - radius
    margins = (sx + x - half, -x - half, sz + z - radius, -z - radius,
               sy - depth, y + radius, depth, gap)
    if not math.isfinite(travel) or not all(math.isfinite(value) and value > margin for value in margins):
        raise ValueError("Not a separated finish from a non-edge, single-face contact")
    fraction = depth / travel
    if not 0 < fraction < 1:
        raise ValueError("Unrepresentable exit fraction")
    return FaceSeparationReference(depth, travel, gap, fraction)


def review_fixed_root_face_separation(*, root, joint, tip, lift_cm, diameter_cm,
                                      box_min, box_max, margin_cm, max_length_cm,
                                      max_bend_degrees):
    """Review only the root section against one face during a linear middle-joint lift.

    The three start points lie on +X with equal Y and Z. Root and tip stay
    fixed; the joint moves in +Y. Length and bend limits cover both ideal
    sections. Only the root section's contact pair is reviewed. The second
    section, head, and all other collision pairs remain unchecked.
    """
    a, j, b = (_vector(p, name) for p, name in ((root, "root"), (joint, "joint"), (tip, "tip")))
    lo, hi = _vector(box_min, "box min"), _vector(box_max, "box max")
    lift, diameter, margin, limit, bend_limit = (
        _number(v, name) for v, name in ((lift_cm, "joint lift"), (diameter_cm, "diameter"),
                                        (margin_cm, "face margin"), (max_length_cm, "length limit"),
                                        (max_bend_degrees, "bend limit"))
    )
    if (not a[0] < j[0] < b[0] or a[1:] != j[1:] or a[1:] != b[1:]
            or min(lift, diameter, margin, limit) <= 0 or not 0 <= bend_limit <= 180
            or any(x >= y for x, y in zip(lo, hi))):
        raise ValueError("Expected a straight +X pair, outward lift and explicit valid limits")
    runs = (j[0] - a[0], b[0] - j[0])
    lengths = tuple(math.hypot(run, lift) for run in runs)
    bend = math.degrees(sum(math.atan2(lift, run) for run in runs))
    if any(length > limit or not math.isfinite(length) for length in lengths) or bend > bend_limit:
        raise ValueError("Requested lift exceeds section length or bend limit")

    r = diameter * 0.5
    d = a[1] - hi[1]
    depth = r - d
    # At lift h the minimum Y is at the fixed end, minus the Y projection
    # of the circular end disk: r * run / hypot(run, h). This projection
    # decreases with h, so initial far-face clearance is sufficient.
    gap = d - r * (runs[0] / lengths[0])
    margins = (a[0] - lo[0] - r, hi[0] - j[0] - r,
               a[2] - lo[2] - r, hi[2] - a[2] - r,
               a[1] - lo[1] - r, d, depth, gap)
    if not all(math.isfinite(value) and value > margin for value in margins):
        raise ValueError("Not a single-face start with a separated finish")
    exit_lift = runs[0] * math.sqrt((depth / d) * (r / d + 1.0))
    fraction = exit_lift / lift
    if not 0 < fraction < 1:
        raise ValueError("Unrepresentable exit fraction")
    return FixedRootFaceReference(depth, gap, fraction, lengths, bend)


def review_chain_plane_escape(*, points, lifts_cm, diameters_cm, plane_y, max_length_cm, margin_cm):
    """Review ideal cylinders against one infinite plane, not a scene or motion.

    Start points are ordered along +X at a common Y and Z. X/Z are fixed;
    each point's nonnegative Y lift is linear in the same time parameter.
    The first point must remain fixed. Length grows monotonically, and each
    section's signed gap is nondecreasing, for this input family only.
    """
    if (not isinstance(points, (tuple, list)) or len(points) < 2
            or not isinstance(lifts_cm, (tuple, list)) or len(lifts_cm) != len(points)
            or not isinstance(diameters_cm, (tuple, list)) or len(diameters_cm) != len(points) - 1):
        raise ValueError("Expected N points, N lifts and N−1 diameters")
    ps = tuple(_vector(p, "chain point") for p in points)
    lifts = tuple(_number(v, "point lift") for v in lifts_cm)
    radii = tuple(_number(v, "section diameter") * 0.5 for v in diameters_cm)
    plane = _number(plane_y, "plane Y")
    limit = _number(max_length_cm, "length limit")
    margin = _number(margin_cm, "final gap margin")
    if (lifts[0] != 0 or any(v < 0 for v in lifts) or any(r <= 0 for r in radii)
            or min(limit, margin) <= 0 or any(p[1:] != ps[0][1:] for p in ps)):
        raise ValueError("Expected a straight chain, fixed root, positive sizes and outward lifts")

    offset = ps[0][1] - plane
    sections = []
    for i, (a, b, r, la, lb) in enumerate(zip(ps, ps[1:], radii, lifts, lifts[1:])):
        run = b[0] - a[0]
        length = math.hypot(run, lb - la)
        if not (0 < run <= length <= limit):
            raise ValueError(f"Section {i}: reversed, zero or exceeds maximum length")
        # Gap(t) = offset + min(la, lb)*t − r*run/hypot(run, (lb−la)*t).
        # The endpoint term can only increase; the projected radius can only decrease.
        initial = offset - r
        final = offset + min(la, lb) - r * (run / length)
        if not math.isfinite(initial) or not math.isfinite(final) or not final > margin:
            raise ValueError(f"Section {i}: final gap to plane not confirmed")
        sections.append(ChainSectionPlaneReference(i, initial, final, length))
    return tuple(sections)


def review_chain_plane_escape_geometry(*, points, lifts_cm, diameters_cm, plane_y,
                                       max_length_cm, margin_cm, max_bend_degrees):
    """Review the ideal chain's plane gaps, lengths and continuous joint bends only."""
    limit = _number(max_bend_degrees, "bend limit")
    if not 0 <= limit <= 180:
        raise ValueError("Expected an explicit bend limit in [0, 180] degrees")
    sections = review_chain_plane_escape(points=points, lifts_cm=lifts_cm, diameters_cm=diameters_cm,
                                        plane_y=plane_y, max_length_cm=max_length_cm, margin_cm=margin_cm)
    slopes = tuple((float(y) - float(x)) / (float(b[0]) - float(a[0]))
                   for a, b, x, y in zip(points, points[1:], lifts_cm, lifts_cm[1:]))
    if not all(math.isfinite(s) for s in slopes):
        raise ValueError("Unrepresentable section slope")

    joints = []
    for i, (a, b) in enumerate(zip(slopes, slopes[1:]), start=1):
        # The bend is |atan(b*t) - atan(a*t)|. The signed derivative has
        # numerator (b-a)*(1-a*b*t*t), so same-sign slopes can peak inside.
        t = 0.0 if a == b else 1.0
        if a != b and ((a > 0 and b > 0) or (a < 0 and b < 0)):
            peak_rate = math.sqrt(abs(a)) * math.sqrt(abs(b))
            if not math.isfinite(peak_rate):
                raise ValueError(f"Joint {i}: unrepresentable peak fraction")
            if peak_rate > 1:
                t = 1 / peak_rate
        peak = math.degrees(abs(math.atan(b * t) - math.atan(a * t)))
        if peak > limit:
            raise ValueError(f"Joint {i}: peak bend {peak:g} degrees at t={t:g} exceeds limit")
        joints.append(ChainJointBendReference(i, peak, t))
    return ChainPlaneGeometryReference(sections, tuple(joints))


def review_chain_plane_escape_with_tip_eye(*, points, lifts_cm, diameters_cm, plane_y,
                                           max_length_cm, margin_cm, max_bend_degrees,
                                           eye_radius_cm):
    """Also require clearance of a sphere centered exactly at the last point.

    No eye overlap is allowed at the start, even if the proposed lift would
    create a gap later. This cannot validate a displaced center, claws, or an
    installed Unreal collider. Like the section review, this is model-only.
    """
    radius = _number(eye_radius_cm, "eye radius")
    if radius <= 0:
        raise ValueError("Expected an explicit positive eye radius")
    chain = review_chain_plane_escape_geometry(
        points=points, lifts_cm=lifts_cm, diameters_cm=diameters_cm, plane_y=plane_y,
        max_length_cm=max_length_cm, margin_cm=margin_cm, max_bend_degrees=max_bend_degrees,
    )
    initial_gap = (float(points[-1][1]) - float(plane_y)) - radius
    final_gap = initial_gap + float(lifts_cm[-1])
    if not math.isfinite(initial_gap) or not math.isfinite(final_gap) or not initial_gap > float(margin_cm):
        raise ValueError("Eye is not clear of the plane for the entire transition")
    return ChainPlaneEyeReference(chain, initial_gap, final_gap)
